#!/usr/bin/env python3
"""Publish station outlines and whether map -> base_link is inside them."""

import math

import rospy
import tf2_ros
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

from interaction_state_machine.stations import load_stations


class StationHandlingNode:
    def __init__(self):
        self._stations = load_stations(rospy.get_param('~stations'))
        self._map_frame = rospy.get_param('~map_frame', 'map')
        self._robot_frame = rospy.get_param('~robot_frame', 'base_link')
        rate = float(rospy.get_param('~publish_rate', 10.0))
        timeout = float(rospy.get_param('~transform_timeout', 0.05))
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError('publish_rate must be positive and finite')
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError('transform_timeout must be nonnegative and finite')
        if not all(isinstance(frame, str) and frame.strip()
                   for frame in (self._map_frame, self._robot_frame)):
            raise ValueError('map_frame and robot_frame must be nonempty strings')
        self._timeout = rospy.Duration(timeout)
        self._last_inside = None
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer)
        self._publisher = rospy.Publisher(
            '/enter_station', Bool, queue_size=1, latch=True)
        self._marker_publisher = rospy.Publisher(
            '/interaction/station_markers', MarkerArray, queue_size=1, latch=True)
        self._publish_markers()
        self._timer = rospy.Timer(rospy.Duration(1.0 / rate), self._on_timer)
        rospy.loginfo('Station handling: %d stations, TF %s -> %s, %.1f Hz',
                      len(self._stations), self._map_frame, self._robot_frame, rate)

    def _publish_markers(self):
        markers = MarkerArray()
        for index, station in enumerate(self._stations):
            marker = Marker()
            marker.header.frame_id = self._map_frame
            marker.header.stamp = rospy.Time.now()
            marker.ns = 'stations'
            marker.id = index
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.1
            marker.color.r = 1.0
            marker.color.a = 1.0
            corners = station.corners()
            marker.points = [Point(x=x, y=y, z=0.05)
                             for x, y in corners + (corners[0],)]
            markers.markers.append(marker)
        self._marker_publisher.publish(markers)

    def _on_timer(self, _event):
        try:
            transform = self._buffer.lookup_transform(
                self._map_frame, self._robot_frame, rospy.Time(0), self._timeout)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            rospy.logwarn_throttle(5.0, 'Station handling waiting for TF %s -> %s: %s',
                                   self._map_frame, self._robot_frame, error)
            return

        position = transform.transform.translation
        if not math.isfinite(position.x) or not math.isfinite(position.y):
            rospy.logwarn_throttle(5.0, 'Station handling received a nonfinite position')
            return
        matches = [station.name for station in self._stations
                   if station.contains(position.x, position.y)]
        inside = bool(matches)
        self._publisher.publish(Bool(data=inside))
        if inside != self._last_inside:
            rospy.loginfo('Station handling: enter_station=%s, position=(%.3f, %.3f), stations=%s',
                          inside, position.x, position.y, ', '.join(matches) or 'none')
            self._last_inside = inside


def main():
    rospy.init_node('station_handling')
    try:
        node = StationHandlingNode()
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        rospy.logfatal('Invalid station handling configuration: %s', error)
        raise SystemExit(1)
    rospy.spin()


if __name__ == '__main__':
    main()
