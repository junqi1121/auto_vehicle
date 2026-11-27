#!/usr/bin/env python3
"""Publish normal limits or the tracker-authorized hold-A speed ceiling."""

import threading
import math
import time

import rospy
from std_msgs.msg import Bool, Float32, Int16, Int32

from interaction_state_machine.speed_limits import SpeedLimitArbiter


class SpeedLimitNode:
    def __init__(self):
        self._lock = threading.Lock()
        self._arbiter = SpeedLimitArbiter()
        self._force_received = None
        self._force_timeout = float(rospy.get_param('~force_forward_timeout', 0.3))
        if not math.isfinite(self._force_timeout) or not 0.1 <= self._force_timeout <= 0.5:
            raise ValueError('force_forward_timeout must be between 0.1 and 0.5 seconds')
        self._publisher = rospy.Publisher(
            '/speed_limit', Float32, queue_size=10, latch=True)
        self._publisher.publish(Float32(data=self._arbiter.limit))
        self._non_obstacle_publisher = rospy.Publisher(
            '/speed_limit/non_obstacle', Float32, queue_size=1, latch=True)
        self._non_obstacle_publisher.publish(Float32(data=self._arbiter.non_obstacle_limit))
        self._subscribers = [
            rospy.Subscriber('/collision_data', Int16, self._on_collision, queue_size=10),
            rospy.Subscriber('/interaction/state', Int32, self._on_interaction, queue_size=10),
            rospy.Subscriber('/replan_manager/replan_active', Bool, self._on_replanning, queue_size=10),
            rospy.Subscriber('/force_forward/speed_limit', Float32, self._on_force_limit, queue_size=1),
        ]
        self._timer = rospy.Timer(rospy.Duration(0.1), self._on_timer)
        rospy.loginfo('Speed limit ready: normal arbitration plus tracker-authorized hold-A cap')

    def _expire_force_locked(self):
        if (self._force_received is None
                or time.monotonic() - self._force_received > self._force_timeout):
            self._arbiter.update_force_forward_limit(0.0)

    def _on_force_limit(self, message):
        with self._lock:
            previous = self._arbiter.limit
            self._force_received = time.monotonic()
            self._arbiter.update_force_forward_limit(message.data)
            limit = self._arbiter.limit
            if limit != previous:
                self._publisher.publish(Float32(data=limit))
                rospy.loginfo('Speed limit: %.2f m/s (authorized hold-A cap)', limit)

    def _update(self, source, state):
        with self._lock:
            previous = self._arbiter.limit
            self._expire_force_locked()
            if source == 'collision':
                supported = state in self._arbiter.COLLISION_LIMITS
                self._arbiter.update_collision(state)
            elif source == 'interaction':
                supported = state in self._arbiter.INTERACTION_LIMITS
                self._arbiter.update_interaction(state)
            else:
                supported = True
                self._arbiter.update_replanning(state)
            if not supported:
                rospy.logwarn_throttle(
                    5.0, 'Unsupported %s state %d: using 0 m/s', source, state)
            limit = self._arbiter.limit
            self._non_obstacle_publisher.publish(Float32(data=self._arbiter.non_obstacle_limit))
            if limit != previous:
                self._publisher.publish(Float32(data=limit))
                rospy.loginfo('Speed limit: %.2f m/s (%s=%d)', limit, source, state)

    def _on_collision(self, message):
        self._update('collision', message.data)

    def _on_interaction(self, message):
        self._update('interaction', message.data)

    def _on_replanning(self, message):
        # Retain the last activity state if the manager is silent: silence must
        # not lift a previously active cap. Tracker/collision watchdogs handle
        # loss of the manager's chosen path independently.
        self._update('replanning', message.data)

    def _on_timer(self, _event):
        with self._lock:
            self._expire_force_locked()
            self._publisher.publish(Float32(data=self._arbiter.limit))
            self._non_obstacle_publisher.publish(Float32(data=self._arbiter.non_obstacle_limit))


def main():
    rospy.init_node('speed_limit')
    node = SpeedLimitNode()
    rospy.spin()


if __name__ == '__main__':
    main()
