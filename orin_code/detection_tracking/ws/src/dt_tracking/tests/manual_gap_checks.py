#!/usr/bin/env python3
"""Optional operator-run CPU checks; no ROS imports, node startup or GPU work.

This file is not registered with catkin or run by the installation/build scripts.
It uses the package YAML and the actual tracking core. See docs/MANUAL_REVIEW.md.
"""

import os
from pathlib import Path
import sys
import unittest

# Limit native numerical-library threads only within this manually run process.
for variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS',
                 'NUMEXPR_NUM_THREADS'):
    os.environ[variable] = '1'
sys.dont_write_bytecode = True
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT / 'src'))

import numpy as np
import yaml

from dt_tracking.core import Detection, MultiObjectTracker


class GapBehaviorChecks(unittest.TestCase):
    def setUp(self):
        with (PACKAGE_ROOT / 'config' / 'tracker.yaml').open() as stream:
            self.options = yaml.safe_load(stream)

    def detection(self, x=0.0, velocity=None):
        return Detection(
            class_id=self.options['class_names'].index('car'),
            class_name='car', score=0.9,
            state=np.array([x, 0.0, 1.0, 0.0, 4.0, 2.0, 1.5], dtype=float),
            velocity=None if velocity is None else np.array(velocity, dtype=float))

    def assert_finite_track(self, track):
        self.assertTrue(np.isfinite(track.state).all(), 'nonfinite state/velocity')
        self.assertTrue(np.isfinite(track.kf.P).all(), 'nonfinite covariance')

    def test_stationary_id_survives_stream_gaps(self):
        """A last-matched object keeps its identity across missing input frames."""
        tracker = MultiObjectTracker(self.options)
        stamp = 100.0
        initial = tracker.update([self.detection()], stamp)[0]
        identifier = initial.identifier
        for hits, gap in enumerate((1.3, max(3.0, self.options['max_age_seconds'] + 1.0)), 2):
            with self.subTest(gap_seconds=gap):
                stamp += gap
                tracks = tracker.update([self.detection()], stamp)
                self.assertEqual(len(tracks), 1)
                self.assertEqual(tracks[0].identifier, identifier)
                self.assertEqual(tracks[0].hits, hits)
                self.assert_finite_track(tracks[0])

    def test_moving_id_uses_elapsed_seconds_across_gaps(self):
        """Known constant motion must predict to measurement time without a dt cap."""
        # Seed a known synthetic velocity to isolate time propagation from
        # initial velocity estimation. This does not change the launch config.
        options = dict(self.options, use_initial_detector_velocity=True)
        tracker = MultiObjectTracker(options)
        stamp, start_stamp, start_x, speed = 100.0, 100.0, -10.0, 4.0
        identifier = tracker.update(
            [self.detection(start_x, [speed, 0.0, 0.0])], stamp)[0].identifier
        for gap in (1.3, max(4.0, self.options['max_age_seconds'] + 1.0)):
            with self.subTest(gap_seconds=gap):
                stamp += gap
                expected_x = start_x + speed * (stamp - start_stamp)
                tracks = tracker.update([self.detection(expected_x)], stamp)
                self.assertEqual(len(tracks), 1)
                self.assertEqual(tracks[0].identifier, identifier)
                np.testing.assert_allclose(tracks[0].state[:3], [expected_x, 0.0, 1.0],
                                           rtol=0.0, atol=1e-7)
                np.testing.assert_allclose(tracks[0].state[7:10], [speed, 0.0, 0.0],
                                           rtol=0.0, atol=1e-7)
                self.assert_finite_track(tracks[0])

    def test_resumed_empty_frame_expires_missing_object(self):
        """Resumption with no match must not retain an expired ghost object."""
        tracker = MultiObjectTracker(self.options)
        tracker.update([self.detection()], 100.0)
        stamp = 100.0 + self.options['max_age_seconds'] + 1.3
        self.assertEqual(tracker.update([], stamp), [])

    def test_previously_unmatched_object_does_not_revive_after_pause(self):
        """A stream pause must not grant lost objects indefinite reassociation."""
        tracker = MultiObjectTracker(self.options)
        identifier = tracker.update([self.detection()], 100.0)[0].identifier
        short_gap = min(0.2, self.options['max_age_seconds'] * 0.5)
        self.assertEqual(len(tracker.update([], 100.0 + short_gap)), 1)
        tracks = tracker.update([self.detection()],
                                100.0 + self.options['max_age_seconds'] + 1.3)
        self.assertEqual(len(tracks), 1)
        self.assertGreater(tracks[0].identifier, identifier)
        self.assertEqual(tracks[0].hits, 1)
        self.assert_finite_track(tracks[0])

    def test_expired_object_releases_capacity_on_resumption(self):
        """An unmatched old track must not prevent a new object from being born."""
        tracker = MultiObjectTracker(dict(self.options, max_tracks=1))
        identifier = tracker.update([self.detection()], 100.0)[0].identifier
        # Well outside the configured spatial association gate and box footprint.
        new_x = max(100.0, self.options['distance_gate_m'] + 20.0)
        tracks = tracker.update([self.detection(new_x)],
                                100.0 + self.options['max_age_seconds'] + 1.3)
        self.assertEqual(len(tracks), 1)
        self.assertGreater(tracks[0].identifier, identifier)
        self.assertAlmostEqual(tracks[0].state[0], new_x)
        self.assert_finite_track(tracks[0])

    def test_backward_time_resets_without_reusing_ids(self):
        """Removing the gap reset must preserve the separate backward-time reset."""
        tracker = MultiObjectTracker(self.options)
        identifier = tracker.update([self.detection()], 100.0)[0].identifier
        tracker.update([self.detection()], 100.2)
        tracks = tracker.update([self.detection()], 99.0)
        self.assertEqual(tracker.last_event, 'backward_timestamp_reset')
        self.assertEqual(len(tracks), 1)
        self.assertGreater(tracks[0].identifier, identifier)
        self.assertEqual(tracks[0].hits, 1)
        self.assert_finite_track(tracks[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
