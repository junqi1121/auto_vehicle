#!/usr/bin/env python3
"""Test the real launch, topic types, transitions, and latched output."""

import threading
import time
import unittest

import rospy
import rostest
from std_msgs.msg import Bool, Int32, String


class StateMachineRosTest(unittest.TestCase):
    def setUp(self):
        self._condition = threading.Condition()
        self._states = []
        self._subscriber = rospy.Subscriber(
            '/interaction/state', Int32, self._on_state, queue_size=20)
        self._publishers = {
            event: rospy.Publisher('/' + event, Bool, queue_size=10)
            for event in ('enter_station', 'voice_stop', 'pose_stop', 'voice_go')
        }
        self._publishers['voice/command'] = rospy.Publisher(
            '/voice/command', String, queue_size=10)
        deadline = time.monotonic() + 8.0
        while not all(p.get_num_connections() for p in self._publishers.values()):
            if time.monotonic() >= deadline:
                self.fail('State machine did not subscribe to the Bool and String event topics')
            time.sleep(0.02)
        with self._condition:
            self.assertTrue(self._condition.wait_for(lambda: self._states, timeout=5))
            self.assertEqual(self._states, [0])

    def tearDown(self):
        self._subscriber.unregister()
        for publisher in self._publishers.values():
            publisher.unregister()

    def _on_state(self, message):
        with self._condition:
            self._states.append(message.data)
            self._condition.notify_all()

    def _send_and_expect(self, event, value, expected):
        with self._condition:
            count = len(self._states)
            message_type = String if event == 'voice/command' else Bool
            self._publishers[event].publish(message_type(data=value))
            self.assertTrue(self._condition.wait_for(
                lambda: len(self._states) > count, timeout=3),
                'No state transition for {}={}'.format(event, value))
            self.assertEqual(self._states[count:], [expected])

    def _send_without_transition(self, event, value):
        with self._condition:
            count = len(self._states)
            message_type = String if event == 'voice/command' else Bool
            self._publishers[event].publish(message_type(data=value))
            self.assertFalse(self._condition.wait_for(
                lambda: len(self._states) > count, timeout=0.3),
                'Unexpected transition for {}={}'.format(event, value))

    def test_topics_and_state_lifecycle(self):
        # A subscriber joining after startup still receives the initial state.
        self.assertEqual(rospy.wait_for_message(
            '/interaction/state', Int32, timeout=3).data, 0)
        self._send_without_transition('voice_stop', True)
        self._send_without_transition('pose_stop', True)
        self._send_and_expect('enter_station', True, 1)
        self._send_without_transition('voice_go', True)
        self._send_and_expect('enter_station', False, 0)
        self._send_and_expect('enter_station', True, 1)
        self._send_and_expect('voice_stop', True, 2)
        # Latching must also retain the latest nonzero state.
        self.assertEqual(rospy.wait_for_message(
            '/interaction/state', Int32, timeout=3).data, 2)
        self._send_without_transition('voice_go', False)
        self._send_and_expect('voice_go', True, 0)
        self._send_without_transition('enter_station', True)
        self._send_without_transition('enter_station', False)
        self._send_and_expect('enter_station', True, 1)
        self._send_and_expect('pose_stop', True, 2)
        self._send_without_transition('enter_station', False)
        self._send_and_expect('voice_go', True, 0)
        self._send_and_expect('enter_station', True, 1)
        with self._condition:
            self.assertEqual(self._states, [0, 1, 0, 1, 2, 0, 1, 2, 0, 1])

        # String commands use the same transitions as their existing Bool events.
        self._send_without_transition('voice/command', 'unknown')
        self._send_without_transition('voice/command', '')
        self._send_without_transition('voice/command', 'go')
        self._send_and_expect('voice/command', 'stop', 2)
        self._send_without_transition('voice/command', 'stop')
        self._send_without_transition('voice/command', 'unknown')
        self._send_and_expect('voice/command', 'go', 0)
        self._send_without_transition('voice/command', 'stop')
        self._send_without_transition('voice/command', 'go')
        self._send_without_transition('enter_station', True)
        self._send_without_transition('enter_station', False)
        self._send_and_expect('enter_station', True, 1)
        self._send_and_expect('voice_stop', True, 2)
        self._send_and_expect('voice/command', 'go', 0)
        self._send_without_transition('enter_station', False)
        self._send_and_expect('enter_station', True, 1)
        self._send_and_expect('voice/command', 'stop', 2)
        self._send_and_expect('voice_go', True, 0)
        with self._condition:
            self.assertEqual(self._states,
                             [0, 1, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0])


if __name__ == '__main__':
    rospy.init_node('state_machine_ros_test')
    rostest.rosrun('interaction_state_machine', 'state_machine_ros', StateMachineRosTest)
