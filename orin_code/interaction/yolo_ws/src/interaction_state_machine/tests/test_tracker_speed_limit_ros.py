#!/usr/bin/env python3
"""Verify the original compiled tracker using isolated odometry and commands."""

import math
import threading
import time
import unittest

from dynamic_reconfigure.client import Client
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
import rospy
import rostest
import tf2_ros
from std_msgs.msg import Float32, Int16, Int32


class TrackerSpeedLimitRosTest(unittest.TestCase):
    def setUp(self):
        self._condition = threading.Condition()
        self._latest = {}
        self._counts = {}
        self._path = self._make_path()
        self._measured_speed = 0.0
        self._subscribers = [
            rospy.Subscriber(topic, message_type, self._on_sample, callback_args=key)
            for key, topic, message_type in (
                ('limit', '/speed_limit', Float32),
                ('target', '/path_tracker/target_speed', Float32),
                ('direct_target', '/speed_limit_test/direct_target', Float32),
                ('command', '/speed_limit_test/tracker_command', Twist),
                ('direct_command', '/speed_limit_test/direct_command', Twist),
            )
        ]
        self._collision = rospy.Publisher('/collision_data', Int16, queue_size=10)
        self._interaction = rospy.Publisher('/interaction/state', Int32, queue_size=10)
        self._direct = rospy.Publisher('/speed_limit_test/direct_limit', Float32, queue_size=10)
        self._odom = rospy.Publisher('/speed_limit_test/odom', Odometry, queue_size=1)
        self._path_pub = rospy.Publisher('/speed_limit_test/local_path', Path, queue_size=1)
        self._publishers = (self._collision, self._interaction, self._direct, self._odom, self._path_pub)
        self._broadcaster = tf2_ros.TransformBroadcaster()
        self._timer = rospy.Timer(rospy.Duration(0.03), self._publish_inputs)
        deadline = time.monotonic() + 10
        while not all(publisher.get_num_connections() for publisher in self._publishers):
            self.assertLess(time.monotonic(), deadline, 'Tracker/speed-limit subscriptions unavailable')
            time.sleep(0.02)
        self._client = Client('/path_tracker/path_tracker_node', timeout=10)
        self._direct_client = Client('/direct_tracker/path_tracker_node', timeout=10)

    def tearDown(self):
        self._timer.shutdown()
        self._client.close()
        self._direct_client.close()
        for subscriber in self._subscribers:
            subscriber.unregister()
        for publisher in self._publishers:
            publisher.unregister()

    @staticmethod
    def _make_path(curved=False, length=40):
        path = Path()
        path.header.frame_id = 'map'
        for index in range(length):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.orientation.w = 1.0
            if curved:
                # A 2 m radius with sufficient spacing for the tracker's area threshold.
                angle = index * 0.1
                pose.pose.position.x = 2.0 * math.sin(angle)
                pose.pose.position.y = 2.0 * (1 - math.cos(angle))
            else:
                pose.pose.position.x = index * 0.5
            path.poses.append(pose)
        return path

    def _publish_inputs(self, _event):
        with self._condition:
            path = self._path
            measured_speed = self._measured_speed
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'front_link'
        transform.transform.rotation.w = 1.0
        self._broadcaster.sendTransform(transform)
        odom = Odometry()
        odom.header.stamp = rospy.Time.now()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'front_link'
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = measured_speed
        self._odom.publish(odom)
        self._path_pub.publish(path)

    def _on_sample(self, message, key):
        with self._condition:
            self._latest[key] = message.linear.x if isinstance(message, Twist) else message.data
            self._counts[key] = self._counts.get(key, 0) + 1
            self._condition.notify_all()

    def _expect(self, **expected):
        with self._condition:
            counts = {key: self._counts.get(key, 0) for key in expected}

            def matches():
                for key, value in expected.items():
                    if self._counts.get(key, 0) < counts[key] + 3:
                        return False
                    observed = self._latest[key]
                    if callable(value):
                        if not value(observed):
                            return False
                    elif not math.isfinite(observed) or abs(observed - value) > 0.051:
                        return False
                return True

            self.assertTrue(self._condition.wait_for(matches, timeout=6),
                            'Expected {}, got {}'.format(expected, self._latest))

    def test_tracker_caps_and_recovers(self):
        nonpositive = lambda value: math.isfinite(value) and value <= 0.0
        positive = lambda value: math.isfinite(value) and value > 0.0
        # Both tracker instances start with a zero ceiling until a limit arrives.
        self._expect(limit=0.0, target=0.0, direct_target=0.0,
                     command=nonpositive, direct_command=nonpositive)
        self._collision.publish(Int16(data=7))
        self._expect(limit=0.0, target=0.0)
        self._interaction.publish(Int32(data=0))
        self._expect(limit=3.5, target=3.5, command=positive, direct_target=0.0)
        self._interaction.publish(Int32(data=1))
        # The existing target-speed monitor rounds to one decimal place.
        self._expect(limit=1.75, target=1.8)
        self._collision.publish(Int16(data=0))
        self._expect(limit=0.0, target=0.0, command=nonpositive)
        self._interaction.publish(Int32(data=0))
        self._expect(limit=0.0, target=0.0)
        self._collision.publish(Int16(data=3))
        self._expect(limit=1.75, target=1.8)
        self._interaction.publish(Int32(data=2))
        self._expect(limit=0.0, target=0.0, command=nonpositive)
        self._collision.publish(Int16(data=7))
        self._expect(limit=0.0, target=0.0)
        self._interaction.publish(Int32(data=0))
        self._expect(limit=3.5, target=3.5, command=positive)

        # The received cap must not raise the configured maximum.
        self._client.update_configuration({'max_speed': 0.8})
        self._expect(limit=3.5, target=0.8)
        self._client.update_configuration({'max_speed': 3.5})
        self._expect(target=3.5)

        # Curve planning can still choose a speed below the externally imposed cap.
        with self._condition:
            self._path = self._make_path(curved=True)
        self._expect(target=1.4)
        self._interaction.publish(Int32(data=1))
        self._expect(limit=1.75, target=1.4)
        with self._condition:
            self._path = self._make_path()
        self._expect(target=1.8)
        self._interaction.publish(Int32(data=0))
        self._expect(limit=3.5, target=3.5)

        # Keep the existing negative endpoint/braking target for a short path.
        with self._condition:
            self._path = self._make_path(length=20)
        self._expect(target=-1.0, command=nonpositive)
        with self._condition:
            self._path = self._make_path()
        self._expect(target=3.5)

        # Direct subscriber coverage: cap below MIN_SPEED, bad values, and recovery.
        self._direct.publish(Float32(data=1.5))
        self._expect(direct_target=1.5, direct_command=positive)
        self._direct.publish(Float32(data=0.2))
        self._expect(direct_target=0.2)
        self._direct.publish(Float32(data=0.0))
        with self._condition:
            self._measured_speed = 2.0
        self._expect(direct_target=0.0, direct_command=lambda value: value < 0.0)
        with self._condition:
            self._measured_speed = 0.0
        self._expect(direct_target=0.0, direct_command=nonpositive)
        for invalid in (-1.0, float('nan'), float('inf')):
            self._direct.publish(Float32(data=1.5))
            self._expect(direct_target=1.5, direct_command=positive)
            self._direct.publish(Float32(data=invalid))
            self._expect(direct_target=0.0, direct_command=nonpositive)
        self._direct.publish(Float32(data=10.0))
        self._expect(direct_target=3.5, direct_command=positive)
        self._direct_client.update_configuration({'max_speed': 0.4})
        self._expect(direct_target=0.4)
        self._direct_client.update_configuration({'max_speed': 3.5})
        self._expect(direct_target=3.5)


if __name__ == '__main__':
    rospy.init_node('tracker_speed_limit_ros_test')
    rostest.rosrun('interaction_state_machine', 'tracker_speed_limit_ros', TrackerSpeedLimitRosTest)
