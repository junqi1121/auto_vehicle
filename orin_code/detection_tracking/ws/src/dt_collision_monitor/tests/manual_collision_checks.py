#!/usr/bin/env python3
"""Operator-run geometry checks; never executed during implementation.

Run explicitly with the project environment and ``--run``. The production
module is imported only after that flag is checked. These deterministic checks
do not launch ROS, subscribe, publish, replay, or validate vehicle behavior.
"""

import argparse
import copy
import json
import math
import unittest


geometry = None  # Assigned only by the explicit manual entry point below.


class ManualCollisionChecks(unittest.TestCase):
    START = 100.0

    def ego(self, speed=1.0, horizon=3.0, path=None, pose_stamp=None):
        return geometry.ego_trajectory(
            [(0.0, 0.0), (30.0, 0.0)] if path is None else path,
            (-2.9, 0.0), (0.0, 0.0), speed,
            self.START if pose_stamp is None else pose_stamp,
            self.START, horizon)

    def check(self, ego, relative_times, positions, radius=0.1):
        return geometry.check_prediction(
            ego, [self.START + t for t in relative_times], positions,
            radius, self.START)

    def test_same_crossing_point_at_different_times_is_clear(self):
        # The target crosses x=2 before ego's front can reach that location.
        # Both geometric paths intersect; their synchronized occupancy does not.
        result = self.check(self.ego(), [0.0, 0.5, 3.0],
                            [(2.0, -3.0), (2.0, 3.0), (2.0, 3.0)])
        self.assertFalse(result['collision'])
        self.assertTrue(result['coverage_complete'])
        self.assertEqual(result['reason'], 'clear')

    def test_simultaneous_crossing_is_collision(self):
        result = self.check(self.ego(), [0.0, 3.0],
                            [(2.0, -3.0), (2.0, 3.0)])
        self.assertTrue(result['collision'])
        self.assertTrue(result['coverage_complete'])
        self.assertGreater(result['earliest_ttc_sec'], 0.0)
        self.assertLess(result['earliest_ttc_sec'], 2.0)
        self.assertAlmostEqual(result['collision_xy'][0], 2.0)

    def test_stationary_ego_is_hit_by_moving_target(self):
        result = self.check(self.ego(speed=0.0), [0.0, 3.0],
                            [(-1.0, -3.0), (-1.0, 3.0)])
        self.assertTrue(result['collision'])
        self.assertGreater(result['earliest_ttc_sec'], 0.0)
        self.assertLess(result['earliest_ttc_sec'], 1.5)

    def test_swept_check_catches_crossing_between_point_samples(self):
        ego = self.ego(speed=0.0, horizon=0.1)
        endpoints = [(-1.0, -3.0), (-1.0, 3.0)]
        # Each endpoint alone stays beyond the side of the stationary body.
        for point in endpoints:
            isolated = self.check(ego, [0.0, 0.1], [point, point], radius=0.05)
            self.assertFalse(isolated['collision'])
        result = self.check(ego, [0.0, 0.1], endpoints, radius=0.05)
        self.assertTrue(result['collision'])
        self.assertAlmostEqual(result['earliest_ttc_sec'], 0.0)
        self.assertTrue(result['ttc_is_interval_lower_bound'])

    def test_rotating_and_translating_entire_scene_preserves_assessment(self):
        # Independent rigid transform fixture: +90 degrees and a translation.
        def transform(point):
            return (30.0 - point[1], -17.0 + point[0])

        path = [(0.0, 0.0), (30.0, 0.0)]
        target = [(2.0, -3.0), (2.0, 3.0)]
        original = self.check(self.ego(path=path), [0.0, 3.0], target)
        rotated_ego = geometry.ego_trajectory(
            [transform(p) for p in path], transform((-2.9, 0.0)),
            transform((0.0, 0.0)), 1.0, self.START, self.START, 3.0)
        rotated = self.check(rotated_ego, [0.0, 3.0], [transform(p) for p in target])
        self.assertEqual(rotated['collision'], original['collision'])
        self.assertTrue(rotated['collision'])
        self.assertAlmostEqual(rotated['earliest_ttc_sec'], original['earliest_ttc_sec'], places=6)
        expected = transform(original['collision_xy'])
        for actual, wanted in zip(rotated['collision_xy'], expected):
            self.assertAlmostEqual(actual, wanted, places=6)

    def test_path_exhaustion_is_incomplete_not_a_stationary_tail(self):
        ego = self.ego(path=[(0.0, 0.0), (0.5, 0.0)])
        self.assertTrue(ego['truncated'])
        self.assertEqual(ego['reason'], 'path_exhausted')
        self.assertAlmostEqual(ego['horizon_sec'], 0.5)
        self.assertAlmostEqual(ego['samples'][-1][1], 0.5)
        result = self.check(ego, [0.0, 3.0], [(100.0, 100.0)] * 2)
        self.assertFalse(result['collision'])
        self.assertFalse(result['coverage_complete'])
        self.assertEqual(result['reason'], 'partial_coverage')
        self.assertAlmostEqual(result['checked_horizon_sec'], 0.5)

    def test_missing_prediction_beginning_is_incomplete(self):
        result = self.check(self.ego(), [0.5, 3.0], [(100.0, 100.0)] * 2)
        self.assertFalse(result['collision'])
        self.assertFalse(result['coverage_complete'])
        self.assertAlmostEqual(result['checked_start_sec'], 0.5)
        self.assertAlmostEqual(result['checked_horizon_sec'], 2.5)

    def test_expired_prediction_has_no_overlap(self):
        result = self.check(self.ego(), [-3.0, -1.0], [(100.0, 100.0)] * 2)
        self.assertFalse(result['collision'])
        self.assertFalse(result['coverage_complete'])
        self.assertEqual(result['reason'], 'prediction_has_no_time_overlap')
        self.assertEqual(result['checked_horizon_sec'], 0.0)

    def test_collision_in_partial_window_remains_a_collision(self):
        result = self.check(self.ego(speed=0.0), [0.5, 2.0],
                            [(-1.0, -3.0), (-1.0, 3.0)])
        self.assertTrue(result['collision'])
        self.assertFalse(result['coverage_complete'])
        self.assertGreaterEqual(result['earliest_ttc_sec'], 0.5)

    def test_full_pose_age_is_advanced_without_mutating_inputs(self):
        path = [[0.0, 0.0], [30.0, 0.0]]
        rear, front = [-2.9, 0.0], [0.0, 0.0]
        before = copy.deepcopy((path, rear, front))
        ego = geometry.ego_trajectory(
            path, rear, front, 2.0, self.START - 6.0, self.START, 3.0)
        self.assertEqual((path, rear, front), before)
        self.assertAlmostEqual(ego['samples'][0][0], 0.0)
        self.assertAlmostEqual(ego['samples'][0][1], 12.0, places=6)
        self.assertAlmostEqual(ego['samples'][-1][1], 18.0, places=6)
        self.assertAlmostEqual(ego['samples'][-1][0], 3.0)
        self.assertFalse(ego['truncated'])
        times = [self.START, self.START + 3.0]
        positions = [[100.0, 100.0], [100.0, 100.0]]
        inputs_before = copy.deepcopy((ego, times, positions))
        geometry.check_prediction(ego, times, positions, 0.1, self.START)
        self.assertEqual((ego, times, positions), inputs_before)

    def test_zero_speed_holds_measured_pose_for_entire_horizon(self):
        ego = self.ego(speed=0.0, pose_stamp=self.START - 6.0)
        self.assertEqual(ego['reason'], 'stationary')
        self.assertFalse(ego['truncated'])
        self.assertAlmostEqual(ego['horizon_sec'], 3.0)
        for sample in ego['samples']:
            self.assertEqual(sample[1:], (0.0, 0.0, 0.0))

    def test_path_exhausted_before_current_origin_is_rejected(self):
        with self.assertRaises(geometry.GeometryError):
            self.ego(path=[(0.0, 0.0), (0.5, 0.0)], pose_stamp=self.START - 2.0)

    def test_reverse_motion_is_rejected(self):
        with self.assertRaises(geometry.GeometryError):
            self.ego(speed=-0.1)

    def test_nonfinite_and_malformed_inputs_are_rejected(self):
        for speed in (float('nan'), float('inf'), True):
            with self.subTest(speed=speed), self.assertRaises(geometry.GeometryError):
                self.ego(speed=speed)
        ego = self.ego()
        cases = [
            ([0.0, 3.0], [(0.0, float('nan')), (0.0, 0.0)], 0.1),
            ([0.0, float('inf')], [(0.0, 0.0)] * 2, 0.1),
            ([0.0, 3.0], [(0.0, 0.0)] * 2, float('nan')),
            ([0.0, 3.0], [(0.0, 0.0)] * 2, -0.1),
            ([0.0, 3.0], [(0.0, 0.0)], 0.1),
            ([0.0, 0.0], [(0.0, 0.0)] * 2, 0.1),
        ]
        for times, positions, radius in cases:
            with self.subTest(times=times, positions=positions, radius=radius):
                with self.assertRaises(geometry.GeometryError):
                    self.check(ego, times, positions, radius)
        malformed = copy.deepcopy(ego)
        malformed['samples'][0] = (0.0, 0.0, 0.0)
        with self.assertRaises(geometry.GeometryError):
            self.check(malformed, [0.0, 3.0], [(100.0, 100.0)] * 2)

    def test_invalid_options_and_resource_budgets_are_rejected(self):
        invalid = [
            {'unknown_key_for_manual_test': 1.0},
            {'sample_dt_sec': 0.2},
            {'wheelbase_m': 0.0},
            {'vehicle_length_m': 1.0},
            {'side_margin_m': -0.1},
            {'max_samples': 2.5},
            {'max_speed_mps': float('nan')},
        ]
        for options in invalid:
            with self.subTest(options=options), self.assertRaises(geometry.GeometryError):
                geometry.validate_options(options)
        with self.assertRaises(geometry.GeometryError):
            geometry.ego_trajectory(
                [(0.0, 0.0), (30.0, 0.0)], (-2.9, 0.0), (0.0, 0.0),
                0.0, self.START, self.START, 3.0, {'max_samples': 2})

    def test_metadata_is_finite_and_shapes_are_explicit(self):
        ego = self.ego()
        self.assertTrue({'samples', 'horizon_sec', 'requested_horizon_sec',
                         'truncated', 'reason'}.issubset(ego))
        self.assertTrue(all(len(sample) == 4 for sample in ego['samples']))
        self.assertTrue(all(math.isfinite(value) for sample in ego['samples'] for value in sample))
        for target in ([(2.0, -3.0), (2.0, 3.0)], [(100.0, 100.0)] * 2):
            result = self.check(ego, [0.0, 3.0], target)
            self.assertTrue({'collision', 'earliest_ttc_sec', 'collision_xy',
                             'checked_horizon_sec', 'checked_start_sec',
                             'checked_end_sec', 'coverage_complete', 'reason',
                             'ttc_is_interval_lower_bound'}.issubset(result))
            self.assertIsInstance(result['collision'], bool)
            self.assertIsInstance(result['coverage_complete'], bool)
            if result['collision']:
                self.assertEqual(len(result['collision_xy']), 2)
                self.assertTrue(math.isfinite(result['earliest_ttc_sec']))
            else:
                self.assertIsNone(result['earliest_ttc_sec'])
                self.assertIsNone(result['collision_xy'])
            json.dumps(result, allow_nan=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true',
                        help='Explicitly run the operator-only offline geometry checks.')
    arguments = parser.parse_args()
    if not arguments.run:
        parser.error('No checks executed. Supply --run to run these manually.')
    from dt_collision_monitor import geometry
    unittest.main(argv=['manual_collision_checks.py'], verbosity=2)
