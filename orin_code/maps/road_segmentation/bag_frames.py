"""Offline timestamp-aware ROS bag sampling; never connects to a ROS master."""
from pathlib import Path
import hashlib
import json
import time

import numpy as np
import rosbag
import rospy
from PIL import Image
from scipy.spatial.transform import Rotation, Slerp


EXTRACTION_VERSION = 2


def cloud_array(msg):
    codes = {1:'i1', 2:'u1', 3:'i2', 4:'u2', 5:'i4', 6:'u4', 7:'f4', 8:'f8'}
    prefix = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names':[f.name for f in msg.fields],
                      'formats':[prefix+codes[f.datatype] if f.count == 1 else (prefix+codes[f.datatype],(f.count,)) for f in msg.fields],
                      'offsets':[f.offset for f in msg.fields], 'itemsize':msg.point_step})
    # PointCloud2 row padding is independent of the point record layout.
    array = np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,
                       strides=(msg.row_step,msg.point_step)).reshape(-1)
    xyz = np.column_stack([array[k] for k in ('x','y','z')]).astype(np.float32)
    valid = np.isfinite(xyz).all(axis=1)
    ranges = np.zeros(len(xyz), dtype=np.float32)
    ranges[valid] = np.linalg.norm(xyz[valid],axis=1)
    valid &= (ranges > 1) & (ranges < 65)
    if 'timestamp' in dtype.names:
        times = array['timestamp'].astype(np.float64)
    elif 'time' in dtype.names:
        times = msg.header.stamp.to_sec()+array['time'].astype(np.float64)
    else:
        raise ValueError('scan has no per-point timestamp or time field')
    valid &= np.isfinite(times)
    return xyz[valid], times[valid]


class Poses:
    def __init__(self, records, max_gap=1):
        self.times = np.asarray(records['time'],dtype=np.float64)
        self.xyz = np.column_stack([records[k] for k in ('x','y','z')]).astype(np.float64)
        self.rot = Rotation.from_euler('xyz',np.column_stack([records[k] for k in ('roll','pitch','yaw')]))
        self.slerp = Slerp(self.times,self.rot)
        self.max_gap = max_gap

    def at(self, stamp):
        stamp = float(stamp)
        if not np.isfinite(stamp) or stamp < self.times[0] or stamp > self.times[-1]:
            raise ValueError('outside pose coverage')
        right = int(np.clip(np.searchsorted(self.times,stamp,side='right'),1,len(self.times)-1))
        if self.times[right]-self.times[right-1] > self.max_gap and min(abs(stamp-self.times[right]),abs(stamp-self.times[right-1])) > 0.005:
            raise ValueError('long pose gap: conservative skip')
        xyz = np.array([np.interp(stamp,self.times,self.xyz[:,j]) for j in range(3)])
        rotation=self.slerp([stamp])
        matrix=rotation.as_matrix() if hasattr(rotation,'as_matrix') else rotation.as_dcm()
        return matrix[0],xyz

    def world_cloud(self, xyz, stamps):
        """Five-ms groups compensate acquisition motion without huge SO(3) arrays."""
        xyz, stamps = np.asarray(xyz), np.asarray(stamps)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or stamps.shape != (len(xyz),):
            raise ValueError('cloud coordinates and acquisition timestamps do not match')
        finite = np.isfinite(xyz).all(axis=1) & np.isfinite(stamps)
        finite[finite] &= (stamps[finite] >= self.times[0]) & (stamps[finite] <= self.times[-1])
        xyz, stamps = xyz[finite], stamps[finite]
        if not len(xyz):
            return np.empty((0, 3), dtype=xyz.dtype)
        world = np.empty_like(xyz)
        valid = np.ones(len(xyz),dtype=bool)
        bins = np.rint((stamps-stamps.min())/0.005).astype(np.int64)
        for key in np.unique(bins):
            mask = bins == key
            try:
                rotation, translation = self.at(np.median(stamps[mask]))
                world[mask] = xyz[mask].dot(rotation.T)+translation
            except ValueError:
                valid[mask] = False
        return world[valid]


def nearest_message(bag, topic, stamp, half_window=0.8):
    best, difference = None, float('inf')
    for _, msg, _ in bag.read_messages(topics=[topic], start_time=rospy.Time.from_sec(stamp-half_window),end_time=rospy.Time.from_sec(stamp+half_window)):
        delta = abs(msg.header.stamp.to_sec()-stamp)
        if delta < difference:
            best, difference = msg, delta
    return best,difference


def extraction_fingerprint(config, poses):
    """Invalidate derived images, scans and predictions when their inputs change."""
    bag_path = Path(config['bag']).resolve()
    stat = bag_path.stat()
    metadata = {
        'version': EXTRACTION_VERSION,
        'bag': str(bag_path), 'bag_bytes': stat.st_size, 'bag_mtime_ns': stat.st_mtime_ns,
        'sampling': config.get('sampling', {}),
        'calibration': config.get('calibration', {}),
        'max_pose_gap_s': float(poses.max_gap),
    }
    digest = hashlib.sha256(json.dumps(metadata, sort_keys=True, separators=(',', ':')).encode('utf-8'))
    for values in (poses.times, poses.xyz, poses.rot.as_quat()):
        digest.update(np.ascontiguousarray(values, dtype='<f8').tobytes())
    return digest.hexdigest()


def extract_frames(config, poses, indices, guard):
    output = Path(config['output'])/'cache'
    output.mkdir(parents=True,exist_ok=True)
    records = []
    fingerprint = extraction_fingerprint(config, poses)
    with rosbag.Bag(config['bag']) as bag:
        for count, index in enumerate(indices):
            guard.wait_if_busy()
            started = time.monotonic()
            meta_path = output/('%04d.json'%index)
            if meta_path.exists():
                try:
                    cached = json.loads(meta_path.read_text())
                    if not isinstance(cached, dict):
                        raise ValueError('invalid extraction cache metadata')
                    matching = cached.get('extraction_version') == EXTRACTION_VERSION and cached.get('extraction_fingerprint') == fingerprint
                    intact = not cached.get('valid') or all(Path(cached.get(key, '')).is_file() for key in ('image_path', 'cloud_path'))
                    if matching and intact:
                        records.append(cached)
                        guard.checkpoint(time.monotonic()-started)
                        continue
                except (ValueError, OSError, TypeError):
                    pass
            stamp = poses.times[index]
            record = {'index':int(index), 'pose_time':float(stamp),
                      'scan_time':None, 'image_time':None, 'pair_target_time':None,
                      'pair_difference_s':None, 'pair_delta_s':None,
                      'extraction_version':EXTRACTION_VERSION, 'extraction_fingerprint':fingerprint}
            try:
                scan_msg, scan_difference = nearest_message(bag,'/helios_points',stamp,0.25)
                if scan_msg is None or scan_difference > 0.02:
                    raise ValueError('no sufficiently close keyframe scan')
                record.update(scan_time=scan_msg.header.stamp.to_sec(), scan_difference_s=float(scan_difference))
                xyz, point_times = cloud_array(scan_msg)
                if not len(xyz):
                    raise ValueError('empty scan after coordinate/range/point-time filtering')
                pair_target = float(np.median(point_times))
                record.update(pair_target_time=pair_target, scan_points=int(len(xyz)),
                              point_time_min=float(point_times.min()), point_time_max=float(point_times.max()))
                poses.at(pair_target)
                image_msg, difference = nearest_message(bag,'/orbbec/color/image_raw',pair_target)
                if image_msg is None:
                    raise ValueError('no image near scan acquisition midpoint')
                image_time = image_msg.header.stamp.to_sec()
                record.update(image_time=image_time, pair_difference_s=float(difference), pair_delta_s=float(image_time-pair_target))
                if difference > config['sampling']['max_pair_difference_s']:
                    raise ValueError('image too far from scan acquisition midpoint')
                poses.at(image_time)
                image = np.frombuffer(image_msg.data,dtype=np.uint8).reshape(image_msg.height,image_msg.step)[:,:image_msg.width*3].reshape(image_msg.height,image_msg.width,3)
                if image_msg.encoding == 'bgr8': image = image[:,:,::-1]
                elif image_msg.encoding != 'rgb8': raise ValueError('unsupported image encoding')
                # A changed extraction never reuses a previous semantic result.
                stem = '%04d_v%d_%s' % (index, EXTRACTION_VERSION, fingerprint[:16])
                image_path = output/(stem+'.png')
                Image.fromarray(image).save(str(image_path),compress_level=1)
                cloud_path = output/(stem+'_cloud.npz')
                np.savez_compressed(str(cloud_path),xyz=xyz,timestamps=point_times)
                record.update(valid=True,image_path=str(image_path),cloud_path=str(cloud_path),semantics_path=str(output/(stem+'_semantics.npz')))
            except ValueError as error:
                record.update(valid=False,reason=str(error))
            partial_meta = meta_path.with_suffix('.json.partial')
            partial_meta.write_text(json.dumps(record,indent=2,allow_nan=False))
            partial_meta.replace(meta_path)
            records.append(record)
            if count%10 == 0: print('EXTRACT %d/%d keyframe=%d valid=%s'%(count+1,len(indices),index,record['valid']),flush=True)
            guard.checkpoint(time.monotonic()-started)
    return records


def project(xyz_camera, calibration):
    K = np.asarray(calibration['K']).reshape(3,3)
    k1,k2,p1,p2,k3 = calibration['D'][:5]
    z = xyz_camera[:,2]
    x = xyz_camera[:,0]/np.maximum(z,0.01)
    y = xyz_camera[:,1]/np.maximum(z,0.01)
    r2 = x*x+y*y
    radial = 1+k1*r2+k2*r2*r2+k3*r2*r2*r2
    xd = x*radial+2*p1*x*y+p2*(r2+2*x*x)
    yd = y*radial+p1*(r2+2*y*y)+2*p2*x*y
    return np.column_stack((K[0,0]*xd+K[0,2],K[1,1]*yd+K[1,2])),z


def camera_cloud(world, poses, image_time, calibration):
    rotation,translation=poses.at(image_time)
    lidar=(world-translation).dot(rotation)
    extrinsic=np.asarray(calibration['T_camera_from_lidar'])
    return lidar.dot(extrinsic[:3,:3].T)+extrinsic[:3,3]
