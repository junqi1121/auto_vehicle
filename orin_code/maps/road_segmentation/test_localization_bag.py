"""Exercise acquisition timestamps and correction semantics with offline bags."""
from pathlib import Path
import tempfile
import unittest

import numpy as np
import rosbag
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from localization_bag import load_localization


class LocalizationBagTests(unittest.TestCase):
    def setUp(self):
        temporary_root = Path(__file__).resolve().parent / '.cache' / 'tmp'
        temporary_root.mkdir(parents=True, exist_ok=True)
        self.temporary_directory = tempfile.TemporaryDirectory(dir=str(temporary_root))
        self.path = Path(self.temporary_directory.name) / 'localization.bag'
        self.addCleanup(self.temporary_directory.cleanup)

    @staticmethod
    def pose(seconds=100, nanoseconds=0, x=0., quaternion=(0., 0., 0., 1.),
             frame='map', child='body'):
        message = Odometry()
        message.header.stamp = rospy.Time(seconds, nanoseconds)
        message.header.frame_id = frame
        message.child_frame_id = child
        message.pose.pose.position.x = x
        orientation = message.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion
        return message

    def write(self, messages, topic='/localization'):
        with rosbag.Bag(str(self.path), 'w') as bag:
            for index, message in enumerate(messages):
                # Distinct receive times deliberately differ from source stamps.
                bag.write(topic, message, rospy.Time(1000 + index))

    def test_last_correction_wins_and_quaternion_sign_is_equivalent(self):
        self.write([
            self.pose(x=1.),
            self.pose(x=2., quaternion=(0., 0., 2., 0.)),
            self.pose(x=2., quaternion=(0., 0., -2., 0.)),
            self.pose(seconds=101, x=3.),
        ])
        positions, rotations, times, metadata = load_localization(self.path)
        np.testing.assert_array_equal(positions[:, 0], [2., 3.])
        np.testing.assert_allclose(rotations.apply([[1., 0., 0.], [1., 0., 0.]]),
                                   [[-1., 0., 0.], [1., 0., 0.]], atol=1e-12)
        np.testing.assert_array_equal(times, [100., 101.])
        self.assertEqual(metadata, {
            'message_count': 4, 'unique_timestamps': 2,
            'duplicate_timestamps_removed': 2, 'duplicate_stamp_pose_updates': 1,
            'world_frame': 'map', 'child_frame': 'body',
            'source_time_range': [100., 101.],
        })

    def test_nanosecond_grouping_does_not_merge_distinct_float_collisions(self):
        self.write([self.pose(seconds=1793531536, nanoseconds=1, x=1.),
                    self.pose(seconds=1793531536, nanoseconds=2, x=2.),
                    self.pose(seconds=1793531537, x=3.)])
        positions, _, times, metadata = load_localization(self.path)
        self.assertEqual(times[0], times[1])  # Float64 epoch precision limit.
        np.testing.assert_array_equal(positions[:, 0], [1., 2., 3.])
        self.assertEqual(metadata['unique_timestamps'], 3)
        self.assertEqual(metadata['duplicate_timestamps_removed'], 0)

    def test_nanosecond_timestamp_regression_is_rejected(self):
        self.write([self.pose(seconds=1793531536, nanoseconds=2),
                    self.pose(seconds=1793531536, nanoseconds=1)])
        with self.assertRaisesRegex(ValueError, 'went backwards'):
            load_localization(self.path)

    def test_zero_timestamp_is_rejected(self):
        self.write([self.pose(seconds=0), self.pose(seconds=1)])
        with self.assertRaisesRegex(ValueError, 'zero or negative'):
            load_localization(self.path)

    def test_one_unique_timestamp_is_rejected(self):
        self.write([self.pose(), self.pose(x=2.)])
        with self.assertRaisesRegex(ValueError, 'at least two distinct'):
            load_localization(self.path)

    def test_stationary_samples_are_retained(self):
        self.write([self.pose(), self.pose(seconds=101)])
        positions, _, _, metadata = load_localization(self.path)
        np.testing.assert_array_equal(positions, np.zeros((2, 3)))
        self.assertEqual(metadata['unique_timestamps'], 2)

    def test_changed_frames_are_rejected_including_duplicate_timestamps(self):
        for field in ('frame', 'child'):
            with self.subTest(field=field):
                self.write([self.pose(), self.pose(**{field: 'other'})])
                with self.assertRaisesRegex(ValueError, 'changed frames'):
                    load_localization(self.path)

    def test_empty_frames_are_rejected(self):
        for field in ('frame', 'child'):
            with self.subTest(field=field):
                self.write([self.pose(**{field: ' '}), self.pose(seconds=101)])
                with self.assertRaisesRegex(ValueError, 'nonempty'):
                    load_localization(self.path)

    def test_nonfinite_positions_and_invalid_quaternions_are_rejected(self):
        for values, expected in [({'x': np.nan}, 'position contains nonfinite'),
                                 ({'quaternion': (0., np.inf, 0., 1.)}, 'nonfinite'),
                                 ({'quaternion': (0., 0., 0., 0.)}, 'zero norm')]:
            with self.subTest(values=values):
                self.write([self.pose(**values), self.pose(seconds=101)])
                with self.assertRaisesRegex(ValueError, expected):
                    load_localization(self.path)

    def test_missing_topic_is_rejected(self):
        self.write([self.pose(), self.pose(seconds=101)], topic='/other')
        with self.assertRaisesRegex(ValueError, 'missing'):
            load_localization(self.path)

    def test_non_odometry_topic_is_rejected(self):
        self.write([String(data='not odometry')])
        with self.assertRaisesRegex(ValueError, 'must contain nav_msgs/Odometry'):
            load_localization(self.path)


if __name__ == '__main__':
    unittest.main()
