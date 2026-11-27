#!/usr/bin/env python3
"""Expose the interaction state machine through Bool events and voice commands."""

import threading

import rospy
from std_msgs.msg import Bool, Int32, String

from interaction_state_machine.core import InteractionStateMachine


class InteractionStateMachineNode:
    def __init__(self):
        self._lock = threading.Lock()
        self._machine = InteractionStateMachine()
        self._publisher = rospy.Publisher(
            '/interaction/state', Int32, queue_size=10, latch=True)
        self._publisher.publish(Int32(data=self._machine.state))
        self._subscribers = [
            rospy.Subscriber(
                '/' + event, Bool, self._on_event,
                callback_args=event, queue_size=10)
            for event in ('enter_station', 'voice_stop', 'pose_stop', 'voice_go')
        ]
        self._subscribers.append(rospy.Subscriber(
            '/voice/command', String, self._on_voice_command, queue_size=10))
        rospy.loginfo('Interaction state machine ready: /interaction/state (0/1/2)')

    def _on_event(self, message, event):
        self._handle_event(event, message.data)

    def _on_voice_command(self, message):
        event = {'go': 'voice_go', 'stop': 'voice_stop'}.get(message.data)
        if event is not None:
            self._handle_event(event, True)

    def _handle_event(self, event, active):
        # Keep transitions and publication in the same critical section.
        with self._lock:
            previous_state = self._machine.state
            state = self._machine.handle_event(event, active)
            if state != previous_state:
                self._publisher.publish(Int32(data=state))
                rospy.loginfo('Interaction state %d -> %d: /%s=%s',
                              previous_state, state, event, active)


def main():
    rospy.init_node('interaction_state_machine')
    node = InteractionStateMachineNode()
    rospy.spin()


if __name__ == '__main__':
    main()
