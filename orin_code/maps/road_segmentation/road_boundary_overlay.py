#!/usr/bin/env python3
"""Add static road boundaries to the existing local obstacle grid, ROS1.

Offline validation: python3 -B road_boundary_overlay.py --check boundaries.json
No planning parameters, input topics, or existing obstacle cells are changed.
"""
import argparse
import copy
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

from workspace_runtime import activate
from road_boundary_grid import BoundaryIndex, GridGeometry, ValidityGate
from road_boundary_grid import overlay_cells, validate_topic_routes


class OverlayNode:
    def __init__(self, rospy, OccupancyGrid, Bool, String):
        self.rospy, self.Bool, self.String = rospy, Bool, String
        self.lock = threading.Lock()
        self.boundary = None
        self.gate = ValidityGate(boundary_ok=False)
        self.max_cells = int(rospy.get_param('~max_grid_cells', 500000))
        self.margin = float(rospy.get_param('~boundary_margin_m', 0.0))
        self.frame = str(rospy.get_param('~map_frame', 'map')).lstrip('/')
        self.input_grid_topic = rospy.resolve_name(rospy.get_param(
            '~input_grid_topic', '/local_obstacles/grid'))
        self.input_valid_topic = rospy.resolve_name(rospy.get_param(
            '~input_valid_topic', '/local_obstacles/valid'))
        self.output_grid_topic = rospy.resolve_name(rospy.get_param(
            '~output_grid_topic', '/local_obstacles_with_curbs/grid'))
        self.output_valid_topic = rospy.resolve_name(rospy.get_param(
            '~output_valid_topic', '/local_obstacles_with_curbs/valid'))
        # Reject a wiring loop before advertising anything (including false on
        # the original perception-validity topic). ROS remapping is resolved.
        validate_topic_routes(self.input_grid_topic, self.input_valid_topic,
                              self.output_grid_topic, self.output_valid_topic)
        self.grid_pub = rospy.Publisher(
            self.output_grid_topic,
            OccupancyGrid, queue_size=1, latch=True)
        self.valid_pub = rospy.Publisher(
            self.output_valid_topic,
            Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher('~status', String, queue_size=1, latch=True)
        self.valid_pub.publish(Bool(data=False))
        try:
            if not 0.0 <= self.margin <= 0.2 or not 0 < self.max_cells <= 500000:
                raise ValueError('invalid margin or maximum grid cell budget')
            path = rospy.get_param('~boundary_file', str(
                Path(__file__).resolve().parent/'outputs_road_boundary'/'boundary_segments.json'))
            inferred = rospy.get_param('~enable_inferred', True)
            if not isinstance(inferred, bool):
                raise ValueError('enable_inferred must be a boolean')
            self.boundary = BoundaryIndex.load(path, inferred)
            if self.boundary.frame != self.frame:
                raise ValueError('boundary frame does not match configured map_frame')
            self.gate.boundary_ok = True
            self.status('waiting for input grid and validity; enabled edges=%d; enabled inferred segments=%d' %
                        (len(self.boundary.edges), self.boundary.inferred_count))
        except Exception as error:
            self.status('INVALID boundary initialization: %s' % error)
            rospy.logerr('Road boundary overlay disabled: %s', error)
        self.valid_sub = rospy.Subscriber(
            self.input_valid_topic,
            Bool, self.on_valid, queue_size=1)
        self.grid_sub = rospy.Subscriber(
            self.input_grid_topic,
            OccupancyGrid, self.on_grid, queue_size=1, buff_size=4*1024*1024)

    def status(self, text):
        self.status_pub.publish(self.String(data=text))

    def on_valid(self, message):
        with self.lock:
            self.valid_pub.publish(self.Bool(data=self.gate.set_raw(message.data)))

    def on_grid(self, message):
        # A single callback computes at once; queue_size=1 keeps pending work
        # bounded. Validity callbacks share this lock to publish false promptly
        # after an explicitly invalid input, without racing publication.
        with self.lock:
            start = time.monotonic()
            try:
                if self.boundary is None:
                    raise ValueError('boundary file was not loaded successfully')
                stamp = message.header.stamp
                seconds = (float(stamp.to_sec()) if hasattr(stamp, 'to_sec') else
                           float(stamp.secs)+float(stamp.nsecs)*1.e-9)
                if not math.isfinite(seconds) or seconds <= 0.:
                    raise ValueError('grid header timestamp must be finite and nonzero')
                p, q = message.info.origin.position, message.info.origin.orientation
                geometry = GridGeometry(
                    message.info.width, message.info.height, message.info.resolution,
                    (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                    message.header.frame_id, self.max_cells)
                data, stats = overlay_cells(self.boundary, geometry, message.data, self.margin)
                output = copy.copy(message)
                output.data = data
                # Header and info objects are preserved without mutation,
                # including timestamp, sequence, rotated origin and load time.
                self.grid_pub.publish(output)
                self.valid_pub.publish(self.Bool(data=self.gate.grid_ok()))
                stats.update(valid=self.gate.valid,
                             enabled_inferred_segments=self.boundary.inferred_count,
                             enabled_segments=self.boundary.segment_count,
                             processing_ms=round((time.monotonic()-start)*1000., 3))
                self.status(json.dumps(stats, sort_keys=True))
            except Exception as error:
                self.gate.grid_failed()
                self.valid_pub.publish(self.Bool(data=False))
                self.status('INVALID overlay input: %s' % error)
                self.rospy.logerr_throttle(5., 'Road boundary overlay rejected grid: %s' % error)


def main():
    root = activate()
    # Process-local resource controls only. No rate sleeps in live callbacks.
    os.environ['OMP_NUM_THREADS'] = '1'
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    os.environ['MKL_NUM_THREADS'] = '1'
    try:
        os.nice(max(0, 19-os.getpriority(os.PRIO_PROCESS, 0)))
    except (AttributeError, OSError):
        pass
    if '--check' in sys.argv:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--check', required=True)
        parser.add_argument('--disable-inferred', action='store_true')
        args = parser.parse_args()
        try:
            index = BoundaryIndex.load(args.check, not args.disable_inferred)
            print(json.dumps({'valid': True, 'frame_id': index.frame,
                              'enabled_segments': index.segment_count,
                              'enabled_inferred_segments': index.inferred_count,
                              'enabled_edges': len(index.edges)}, sort_keys=True))
        except Exception as error:
            print(json.dumps({'valid': False, 'error': str(error)}))
            return 1
        return 0
    import rospy
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import Bool, String
    rospy.init_node('road_boundary_overlay')
    OverlayNode(rospy, OccupancyGrid, Bool, String)
    rospy.spin()
    return 0


if __name__ == '__main__':
    sys.exit(main())
