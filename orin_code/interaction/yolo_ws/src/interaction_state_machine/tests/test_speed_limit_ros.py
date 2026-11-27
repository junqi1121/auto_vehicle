#!/usr/bin/env python3
"""Verify the speed-limit topic, arbitration, periodic output, and latching."""

import threading
import time
import unittest

import rospy
import rostest
from std_msgs.msg import Float32, Int16, Int32


class SpeedLimitRosTest(unittest.TestCase):
    def setUp(self):
        self._condition = threading.Condition()
        self._limits = []
        self._subscriber = rospy.Subscriber('/speed_limit', Float32, self._on_limit)
        self._collision = rospy.Publisher('/collision_data', Int16, queue_size=10)
        self._interaction = rospy.Publisher('/interaction/state', Int32, queue_size=10)
        deadline = time.monotonic() + 8
        while not self._collision.get_num_connections() or not self._interaction.get_num_connections():
            self.assertLess(time.monotonic(), deadline, 'Speed limit subscriptions unavailable')
            time.sleep(0.02)
        with self._condition:
            self.assertTrue(self._condition.wait_for(lambda: self._limits, timeout=5))

    def tearDown(self):
        self._subscriber.unregister()
        self._collision.unregister()
        self._interaction.unregister()

    def _on_limit(self, message):
        with self._condition:
            self._limits.append(message.data)
            self._condition.notify_all()

    def _expect(self, expected, count):
        self.assertTrue(self._condition.wait_for(
            lambda: len(self._limits) > count and self._limits[-1] == expected, timeout=3),
            'Expected {}, got {}'.format(expected, self._limits[-5:]))

    def _send(self, publisher, message, expected):
        with self._condition:
            count = len(self._limits)
            publisher.publish(message)
            self._expect(expected, count)

    def test_limit_arbitration_and_delivery(self):
        self.assertEqual(rospy.wait_for_message('/speed_limit', Float32, timeout=3).data, 0.0)
        self._send(self._collision, Int16(data=7), 0.0)
        self._send(self._interaction, Int32(data=0), 3.5)
        self._send(self._interaction, Int32(data=1), 1.75)
        self._send(self._collision, Int16(data=0), 0.0)
        self._send(self._interaction, Int32(data=0), 0.0)
        self._send(self._collision, Int16(data=3), 1.75)
        self._send(self._interaction, Int32(data=2), 0.0)
        self._send(self._collision, Int16(data=7), 0.0)
        self._send(self._interaction, Int32(data=0), 3.5)
        self._send(self._collision, Int16(data=1), 0.0)
        self._send(self._collision, Int16(data=7), 3.5)
        self._send(self._collision, Int16(data=6), 0.0)
        self._send(self._collision, Int16(data=7), 3.5)
        self._send(self._interaction, Int32(data=99), 0.0)
        self._send(self._interaction, Int32(data=0), 3.5)
        # Output continues without further changes to either input.
        with self._condition:
            count = len(self._limits)
            self.assertTrue(self._condition.wait_for(lambda: len(self._limits) >= count + 5, timeout=2))
            self.assertEqual(self._limits[-5:], [3.5] * 5)
        message = rospy.wait_for_message('/speed_limit', Float32, timeout=3)
        self.assertEqual(message.data, 3.5)
        self.assertEqual(message._connection_header.get('latching'), '1')


if __name__ == '__main__':
    rospy.init_node('speed_limit_ros_test')
    rostest.rosrun('interaction_state_machine', 'speed_limit_ros', SpeedLimitRosTest)
