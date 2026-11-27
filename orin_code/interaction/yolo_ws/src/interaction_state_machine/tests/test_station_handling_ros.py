#!/usr/bin/env python3
"""Exercise station handling and the state machine with synthetic map TF."""

import math
import threading
import time
import unittest

import rospy
import rostest
import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool, Int32


class StationHandlingRosTest(unittest.TestCase):
    def setUp(self):
        self._condition = threading.Condition()
        self._position = None
        self._inside = None
        self._state = None
        self._station_messages = 0
        self._subscribers = [
            rospy.Subscriber('/enter_station', Bool, self._on_station),
            rospy.Subscriber('/interaction/state', Int32, self._on_state),
        ]
        self._stop = rospy.Publisher('/voice_stop', Bool, queue_size=1)
        self._go = rospy.Publisher('/voice_go', Bool, queue_size=1)
        self._broadcaster = tf2_ros.TransformBroadcaster()
        self._timer = rospy.Timer(rospy.Duration(0.02), self._broadcast)
        deadline = time.monotonic() + 8.0
        while not self._stop.get_num_connections() or not self._go.get_num_connections():
            self.assertLess(time.monotonic(), deadline, 'State machine subscriptions unavailable')
            time.sleep(0.02)
        with self._condition:
            self.assertTrue(self._condition.wait_for(lambda: self._state is not None, timeout=5))

    def tearDown(self):
        self._timer.shutdown()
        for subscriber in self._subscribers:
            subscriber.unregister()
        self._stop.unregister()
        self._go.unregister()

    def _on_station(self, message):
        with self._condition:
            self._inside = message.data
            self._station_messages += 1
            self._condition.notify_all()

    def _on_state(self, message):
        with self._condition:
            self._state = message.data
            self._condition.notify_all()

    def _broadcast(self, _event):
        with self._condition:
            position = self._position
        if position is None:
            return
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = position
        transform.transform.rotation.w = 1.0
        self._broadcaster.sendTransform(transform)

    def _move_and_expect(self, position, inside, state):
        with self._condition:
            count = self._station_messages
            self._position = position
            self.assertTrue(self._condition.wait_for(
                lambda: self._station_messages > count and self._inside == inside
                and self._state == state, timeout=5),
                'At {} expected enter_station={}, state={}; got {}, {}'.format(
                    position, inside, state, self._inside, self._state))

    def _command_and_expect(self, publisher, state):
        with self._condition:
            publisher.publish(Bool(data=True))
            self.assertTrue(self._condition.wait_for(lambda: self._state == state, timeout=3))

    def test_all_stations_and_state_machine(self):
        # No map -> base_link data must not be mistaken for a station exit.
        with self._condition:
            self.assertEqual(self._state, 0)
            self.assertIsNone(self._inside)
        self._move_and_expect((0.0, 0.0), False, 0)
        definitions = rospy.get_param('/station_handling/stations')
        self.assertEqual(len(definitions), 3)
        self.assertEqual(rospy.get_param('/station_handling/robot_frame'), 'base_link')
        for definition in definitions:
            with self.subTest(station=definition['name']):
                start, end = definition['start'], definition['end']
                midpoint = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
                dx, dy = end[0] - start[0], end[1] - start[1]
                length = math.hypot(dx, dy)
                self._move_and_expect(midpoint, True, 1)
                # This is within an axis-aligned box, but beyond the 1 m half-width.
                self._move_and_expect(
                    (midpoint[0] - 1.2 * dy / length, midpoint[1] + 1.2 * dx / length),
                    False, 0)
                self._move_and_expect(midpoint, True, 1)
                self._move_and_expect(
                    (end[0] + 0.2 * dx / length, end[1] + 0.2 * dy / length), False, 0)

        station = definitions[0]
        midpoint = tuple((a + b) / 2 for a, b in zip(station['start'], station['end']))
        self._move_and_expect(midpoint, True, 1)
        self._command_and_expect(self._stop, 2)
        self._command_and_expect(self._go, 0)
        # Repeated true messages from station handling must not re-enter state 1.
        with self._condition:
            count = self._station_messages
            self.assertTrue(self._condition.wait_for(
                lambda: self._station_messages >= count + 4, timeout=3))
            self.assertTrue(self._inside)
            self.assertEqual(self._state, 0)
        self._move_and_expect((0.0, 0.0), False, 0)
        self._move_and_expect(midpoint, True, 1)


if __name__ == '__main__':
    rospy.init_node('station_handling_ros_test')
    rostest.rosrun('interaction_state_machine', 'station_handling_ros', StationHandlingRosTest)
