#!/usr/bin/env python3
"""Publish the complete XYZRGB map once, then serve late ROS 1 subscribers."""
from workspace_runtime import activate
ROOT = activate()

import argparse
import json
import logging
from pathlib import Path
import sys
import time

from resource_guard import ResourceGuard, GuardStopped, GuardResourceExceeded

MAX_PAYLOAD_BYTES = 512 * 1024 * 1024
DEFAULT_PCD = ROOT / 'outputs_trajectory' / 'GlobalMap_XYZRGB.pcd'


def load_cloud(path, frame_id='original_map'):
    """Copy binary PCL XYZRGB bytes directly; preserve XYZ, RGB and point order.

    No per-point Python objects, filtering, conversion, or coordinate transform.
    Accept the exact FLOAT32 x/y/z/rgb format produced by this workspace.
    """
    from sensor_msgs.msg import PointCloud2, PointField

    frame_id = frame_id.strip().lstrip('/')
    if not frame_id or any(c.isspace() for c in frame_id):
        raise ValueError('frame_id must be a nonempty TF frame without whitespace')
    path = Path(path).expanduser().resolve()
    metadata = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline(65537)
            if not line or len(line) > 65536 or stream.tell() > 65536:
                raise ValueError('Invalid or oversized PCD header: '+str(path))
            try:
                tokens = line.decode('ascii').strip().split()
            except UnicodeDecodeError as exc:
                raise ValueError('PCD header must be ASCII') from exc
            if not tokens or tokens[0].startswith('#'):
                continue
            key = tokens[0].upper()
            if key in metadata:
                raise ValueError('Duplicate PCD header key: '+key)
            metadata[key] = tokens[1:]
            if key == 'DATA':
                break
        if metadata.get('DATA') != ['binary']:
            raise ValueError('Expected DATA binary; ASCII/compressed PCD is not supported')
        if (metadata.get('FIELDS') != ['x', 'y', 'z', 'rgb'] or
                metadata.get('SIZE') != ['4']*4 or
                metadata.get('TYPE') != ['F']*4 or
                metadata.get('COUNT', ['1']*4) != ['1']*4):
            raise ValueError('Expected scalar FLOAT32 fields x y z rgb, with no intensity')
        try:
            width = int(metadata['WIDTH'][0])
            height = int(metadata['HEIGHT'][0])
            count = int(metadata['POINTS'][0])
        except (KeyError, IndexError, ValueError) as exc:
            raise ValueError('Invalid PCD WIDTH/HEIGHT/POINTS') from exc
        if width <= 0 or height <= 0 or count != width*height:
            raise ValueError('PCD dimensions must describe a nonempty cloud')
        payload_size = count*16
        if payload_size > MAX_PAYLOAD_BYTES:
            raise ValueError('PCD payload exceeds the 512 MiB shared-machine limit')
        if path.stat().st_size != stream.tell()+payload_size:
            raise ValueError('PCD payload length differs from its point count')
        payload = stream.read(payload_size)
        if len(payload) != payload_size or stream.read(1):
            raise ValueError('PCD changed or was truncated while loading')

    cloud = PointCloud2()
    cloud.header.frame_id = frame_id
    # Static map: leave stamp=0 (latest TF), including when /use_sim_time is set.
    cloud.height = height
    cloud.width = width
    cloud.fields = [PointField(name=name, offset=i*4,
                               datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
    cloud.is_bigendian = False
    cloud.point_step = 16
    cloud.row_step = width*16
    cloud.data = payload
    # Conservatively allow invalid XYZ; never drop or rewrite original points.
    cloud.is_dense = False
    return cloud


def main(argv=None):
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    with ResourceGuard() as guard:
        import rospy
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--pcd', type=Path, default=DEFAULT_PCD,
                            help='Default: outputs_trajectory/GlobalMap_XYZRGB.pcd')
        parser.add_argument('--topic', default='/Segmented_Map')
        parser.add_argument('--frame-id', default='original_map',
                            help='Frame of the stored XYZ; changing this does not transform points')
        parser.add_argument('--check', action='store_true',
                            help='Load and validate the full file without contacting ROS master')
        arguments = sys.argv if argv is None else [sys.argv[0]]+list(argv)
        args = parser.parse_args(rospy.myargv(argv=arguments)[1:])
        guard.wait_if_busy()
        started = time.monotonic()
        cloud = load_cloud(args.pcd, args.frame_id)
        guard.checkpoint(time.monotonic()-started)
        info = {'pcd':str(args.pcd.expanduser().resolve()), 'topic':args.topic,
                'frame_id':cloud.header.frame_id, 'message_type':'sensor_msgs/PointCloud2',
                'points':cloud.width*cloud.height, 'data_bytes':len(cloud.data),
                'fields':[field.name for field in cloud.fields],
                'point_step':cloud.point_step, 'latched':True, 'periodic_republish':False}
        if args.check:
            print(json.dumps(dict(info, check='passed', ros_node_started=False), indent=2))
            return 0
    # Restore normal signal handlers before rospy initializes its own handlers.
    # The low CPU/I/O priority remains in effect for this process and its threads.
    rospy.init_node('segmented_map_publisher', anonymous=True)
    publisher = rospy.Publisher(args.topic, type(cloud), queue_size=1, latch=True)
    rospy.loginfo('Publishing %d XYZRGB points (%.1f MiB) on %s, frame=%s; latched, no periodic resend.',
                  cloud.width*cloud.height, len(cloud.data)/(1024.**2),
                  publisher.resolved_name, cloud.header.frame_id)
    publisher.publish(cloud)
    rospy.loginfo('Map is available to late subscribers. Keep this process running; Ctrl-C stops this publisher.')
    try:
        rospy.spin()
    finally:
        publisher.unregister()
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, ImportError, GuardStopped, GuardResourceExceeded) as exc:
        print('Segmented map publisher: '+str(exc), file=sys.stderr)
        raise SystemExit(1)
