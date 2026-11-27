"""Conservative, visibility-checked map/image semantic fusion."""
import json
import time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import binary_erosion
from PIL import Image, ImageDraw
from bag_frames import project, camera_cloud


class SpatialIndex:
    def __init__(self, points, tile_size=20):
        self.points=points
        self.tile_size=tile_size
        self.origin=np.floor(points[:,:2].min(axis=0)/tile_size)*tile_size
        ij=np.floor((points[:,:2]-self.origin)/tile_size).astype(np.int32)
        self.shape=ij.max(axis=0)+1
        keys=ij[:,0]+int(self.shape[0])*ij[:,1]
        self.order=np.argsort(keys,kind='stable')
        sorted_keys=keys[self.order]
        unique,starts,counts=np.unique(sorted_keys,return_index=True,return_counts=True)
        self.lookup={int(key):(int(start),int(start+count)) for key,start,count in zip(unique,starts,counts)}

    def near(self, position, radius):
        lo=np.floor((position[:2]-radius-self.origin)/self.tile_size).astype(int)
        hi=np.floor((position[:2]+radius-self.origin)/self.tile_size).astype(int)
        parts=[]
        for y in range(max(0,lo[1]),min(self.shape[1]-1,hi[1])+1):
            for x in range(max(0,lo[0]),min(self.shape[0]-1,hi[0])+1):
                span=self.lookup.get(int(x+self.shape[0]*y))
                if span: parts.append(self.order[span[0]:span[1]])
        return np.concatenate(parts) if parts else np.empty(0,dtype=np.int64)


def fusion_signature(config, records):
    import hashlib
    sources=[]
    for path in [Path(config['maps'])/'GlobalMap.pcd',Path(config['maps'])/'transformations.pcd',Path(config['bag']),Path(__file__).resolve().parent/'.models/segformer_b0_cityscapes/provenance.json']:
        stat=path.stat(); sources.append((str(path.resolve()),stat.st_size,stat.st_mtime_ns))
    value={'calibration':config['calibration'],'fusion':config['fusion'],'semantic':config.get('semantic',{}),
           'sampling':config['sampling'],'version':5,'sources':sources,
           'frames':[(r['index'],r.get('image_time'),r.get('extraction_fingerprint')) for r in records if r['valid']]}
    return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()


def fuse(points, poses, records, config, guard):
    output=Path(config['output'])
    signature=fusion_signature(config,records)
    cache=output/'fusion_evidence.npz'
    if cache.exists():
        with np.load(str(cache),allow_pickle=False) as saved:
            if str(saved['signature'])==signature and saved['observations'].shape==(len(points),):
                print('FUSION reuse complete evidence',flush=True)
                return {key:saved[key] for key in ['road','sidewalk','terrain','removable','observations','road_support','remove_support','free_support','static_support']}
    n=len(points)
    evidence={key:np.zeros(n,dtype=np.float32) for key in ['road','sidewalk','terrain','removable']}
    evidence.update({key:np.zeros(n,dtype=np.uint16) for key in ['observations','road_support','remove_support','free_support','static_support']})
    guard.wait_if_busy()
    started=time.monotonic()
    spatial=SpatialIndex(points)
    guard.checkpoint(time.monotonic()-started)
    fc=config['fusion']; radius=config['sampling']['max_distance_m']
    statistics=[]
    valid_records=[r for r in records if r['valid']]
    for count,record in enumerate(valid_records):
        guard.wait_if_busy(); started=time.monotonic()
        with np.load(record['cloud_path']) as cloud:
            world=poses.world_cloud(cloud['xyz'],cloud['timestamps'])
        camera=camera_cloud(world,poses,record['image_time'],config['calibration'])
        camera=camera[(camera[:,2]>1)&(camera[:,2]<radius)]
        pixel,depth=project(camera,config['calibration'])
        with np.load(record['semantics_path']) as semantic:
            height,width=semantic['road'].shape
            valid=(pixel[:,0]>=0)&(pixel[:,0]<width)&(pixel[:,1]>=0)&(pixel[:,1]<height)
            pixel,depth,camera=pixel[valid],depth[valid],camera[valid]
            if len(pixel)<50:
                statistics.append({'index':record['index'],'usable':False,'reason':'too few projected returns'})
                guard.checkpoint(time.monotonic()-started)
                continue
            pixel_tree=cKDTree(pixel)
            _,position=poses.at(record['image_time'])
            indices=spatial.near(position,radius)
            map_camera=camera_cloud(points[indices,:3],poses,record['image_time'],config['calibration'])
            valid=(map_camera[:,2]>1)&(map_camera[:,2]<radius)
            indices=indices[valid]; map_camera=map_camera[valid]
            mp,md=project(map_camera,config['calibration'])
            valid=(mp[:,0]>=0)&(mp[:,0]<width)&(mp[:,1]>=0)&(mp[:,1]<height)
            indices,mp,md,map_camera=indices[valid],mp[valid],md[valid],map_camera[valid]
            distances,neighbors=pixel_tree.query(mp,k=5)
            distance,nearest=distances[:,0],neighbors[:,0]
            tolerance=fc['depth_absolute_tolerance_m']+fc['depth_relative_tolerance']*depth[nearest]
            visible=(distance<=fc['max_pixel_distance'])&(np.abs(md-depth[nearest])<=tolerance)
            # A positive return beyond a map point is a candidate free-space vote.
            # It remains diagnostic until validated; unknown/no return never counts.
            free=(distance<=1.0)&(md+1.0<depth[nearest])
            evidence['free_support'][indices[free]]+=1
            strict=(distance<=1.0)&(np.abs(md-depth[nearest])<=0.20)
            strict &= np.linalg.norm(map_camera-camera[nearest],axis=1)<=0.25
            nearby_depth=np.where(distances<=2.5,depth[neighbors],np.inf)
            front=nearby_depth.min(axis=1)
            back=np.where(distances<=2.5,depth[neighbors],-np.inf).max(axis=1)
            strict &= (md<=front+0.20)&((back-front)<=0.40)
            strict=strict[visible]
            indices=indices[visible]; mp=mp[visible]
            u=np.clip(np.rint(mp[:,0]).astype(int),0,width-1)
            v=np.clip(np.rint(mp[:,1]).astype(int),0,height-1)
            evidence['observations'][indices]+=1
            for key in ['road','sidewalk','terrain','removable']:
                evidence[key][indices]+=semantic[key][v,u].astype(np.float32)
            evidence['road_support'][indices]+=(semantic['road'][v,u]>=fc['road_probability']).astype(np.uint16)
            interior=binary_erosion(semantic['removable']>=fc['removable_probability'],iterations=2)
            evidence['remove_support'][indices]+=(strict&interior[v,u]).astype(np.uint16)
            labels=semantic['label'][v,u]
            static=(labels>=2)&(labels<=8)&(semantic['confidence'][v,u]>=0.7)
            evidence['static_support'][indices]+=static.astype(np.uint16)
            statistics.append({'index':record['index'],'usable':True,'visible_points':len(indices),'scan_projected_points':len(pixel)})
            if count%25==0:
                image=np.asarray(Image.open(record['image_path']).convert('RGB')).copy()
                draw=ImageDraw.Draw(Image.fromarray(image))
                preview=Image.fromarray(image); draw=ImageDraw.Draw(preview)
                for p,z in zip(pixel[::3],depth[::3]):
                    color=(int(min(255,z*8)),255-int(min(255,z*8)),0)
                    draw.ellipse((p[0]-1,p[1]-1,p[0]+1,p[1]+1),fill=color)
                (output/'projection_checks').mkdir(exist_ok=True)
                preview.save(str(output/'projection_checks'/('%04d.jpg'%record['index'])),quality=85)
        if count%10==0 or count+1==len(valid_records):
            print('FUSION %d/%d visible=%d elapsed=%.2fs'%(count+1,len(valid_records),len(indices),time.monotonic()-started),flush=True)
        guard.checkpoint(time.monotonic()-started)
    del spatial
    denominator=np.maximum(evidence['observations'],1)
    for key in ['road','sidewalk','terrain','removable']: evidence[key]/=denominator
    with (output/'fusion_evidence.partial').open('wb') as stream:
        np.savez(stream,signature=np.asarray(signature),**evidence)
    (output/'fusion_evidence.partial').replace(cache)
    (output/'fusion_frames.json').write_text(json.dumps(statistics,indent=2))
    return evidence
