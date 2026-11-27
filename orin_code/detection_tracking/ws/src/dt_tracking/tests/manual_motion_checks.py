#!/usr/bin/env python3
"""Operator-run synthetic CPU motion checks; never run by build/start scripts.

Clean analytic fixtures deliberately lower observation/process noise and relax
future uncertainty bounds. Passing these checks is not validation of production
noise settings, sensor accuracy, ROS timing, TF or vehicle prediction quality.
"""

import os
from pathlib import Path
import sys
import unittest

for variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS',
                 'NUMEXPR_NUM_THREADS'):
    os.environ[variable] = '1'
sys.dont_write_bytecode = True
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT / 'src'))

import numpy as np
import yaml

from dt_tracking.core import Detection, MultiObjectTracker
from dt_tracking.motion import MotionEstimator, ct_predict, ct_transition, validated_options


class MotionChecks(unittest.TestCase):
    def setUp(self):
        with (PACKAGE_ROOT / 'config' / 'tracker.yaml').open() as stream:
            self.tracker_options = yaml.safe_load(stream)
        self.motion_options = dict(self.tracker_options.get('motion', {}))
        self.motion_options.update(position_variance=0.01, acceleration_noise_std=0.5,
                                   turn_acceleration_noise_std=0.02,
                                   max_forecast_position_std_m=100.0)

    def feed(self, estimator, position_at, count=61):
        for index in range(count):
            elapsed = index * 0.1
            estimator.observe(position_at(elapsed), 100.0 + elapsed, 0.9)
        return 100.0 + (count - 1) * 0.1

    def assert_finite_result(self, result):
        for key in ('speed', 'speed_std', 'yaw_rate', 'yaw_rate_std',
                    'last_observation_stamp', 'source_age_sec', 'observation_age_sec'):
            self.assertTrue(np.isfinite(result[key]), key)
        self.assertTrue(np.isfinite(result['velocity_xy']).all())
        self.assertEqual(len(result['positions_xy']), len(result['position_std']))
        self.assertEqual(len(result['positions_xy']), len(result['time_from_start']))
        if result['valid']:
            self.assertTrue(result['motion_valid'])
            self.assertEqual(len(result['positions_xy']), 31)
            self.assertAlmostEqual(result['time_from_start'][-1], 3.0)
            self.assertTrue(np.isfinite(result['positions_xy']).all())
            self.assertTrue(np.isfinite(result['position_std']).all())
        else:
            self.assertEqual(result['positions_xy'], [])
        if result['yaw_rate_valid']:
            self.assertTrue(result['motion_valid'])

    def test_straight_motion_compensates_age_without_mutating_filter(self):
        estimator = MotionEstimator('car', self.motion_options)
        velocity = np.array([2.0, 0.5])
        stamp = self.feed(estimator, lambda t: velocity * t)
        ct_before = tuple(value.copy() for value in estimator.ct)
        samples_before = [(time, position.copy()) for time, position in estimator.samples]
        first = estimator.forecast(stamp, stamp + 0.3)
        second = estimator.forecast(stamp, stamp + 0.3)
        self.assertTrue(first['valid'], first['reason'])
        self.assertEqual(first, second)
        self.assert_finite_result(first)
        np.testing.assert_allclose(first['velocity_xy'], velocity, atol=0.05)
        np.testing.assert_allclose(first['positions_xy'][0], velocity * 6.3, atol=0.15)
        np.testing.assert_allclose(first['positions_xy'][-1], velocity * 9.3, atol=0.3)
        for before, after in zip(ct_before, estimator.ct):
            np.testing.assert_array_equal(before, after)
        for (old_time, old_position), (new_time, new_position) in zip(samples_before, estimator.samples):
            self.assertEqual(old_time, new_time)
            np.testing.assert_array_equal(old_position, new_position)
        self.assertEqual(estimator.last_observation_stamp, stamp)
        fresh = estimator.forecast(stamp, stamp)
        self.assertGreaterEqual(first['position_std'][0], fresh['position_std'][0])

    def test_coordinated_turn_mean_matches_analytic_arc_and_zero_rate_limit(self):
        options = validated_options(self.motion_options)
        covariance = np.eye(5) * 0.01
        speed, course, dt = 3.0, 0.4, 1.3
        for omega in (0.2, -0.2):
            state = np.array([1.0, -2.0, speed * np.cos(course), speed * np.sin(course), omega])
            predicted, updated_covariance = ct_predict(state, covariance, dt, options)
            end_course = course + omega * dt
            expected = [state[0] + speed / omega * (np.sin(end_course) - np.sin(course)),
                        state[1] + speed / omega * (np.cos(course) - np.cos(end_course)),
                        speed * np.cos(end_course), speed * np.sin(end_course), omega]
            np.testing.assert_allclose(predicted, expected, atol=1e-10)
            self.assertTrue(np.isfinite(updated_covariance).all())
            self.assertGreaterEqual(np.linalg.eigvalsh(updated_covariance).min(), -1e-10)
            self.assertAlmostEqual(np.linalg.norm(predicted[2:4]), speed)
        straight = state.copy()
        straight[4] = 0.0
        almost_straight = straight.copy()
        almost_straight[4] = 1e-9
        a, _ = ct_predict(straight, covariance, 1.3, options)
        b, _ = ct_predict(almost_straight, covariance, 1.3, options)
        np.testing.assert_allclose(a, b, atol=1e-7)
        np.testing.assert_allclose(a[:2], straight[:2] + straight[2:4] * dt, atol=1e-10)
        np.testing.assert_array_equal(a[2:4], straight[2:4])
        # Direction can cross +/-pi without a heading-state discontinuity.
        crossing_course = np.pi - 0.05
        crossing = np.array([0.0, 0.0, speed * np.cos(crossing_course),
                             speed * np.sin(crossing_course), 0.2])
        crossed, _ = ct_predict(crossing, covariance, 1.0, options)
        self.assertAlmostEqual(np.arctan2(crossed[3], crossed[2]), -np.pi + 0.15)

    def test_analytic_transition_jacobian_matches_finite_differences(self):
        # Operator-run algebra check, independent of observation fixtures.
        for omega in (0.0, 1e-9, -1e-9, 0.35, -0.35):
            for dt in (0.1, 1.3):
                state = np.array([1.0, -2.0, 3.0, -0.7, omega])
                _, analytic = ct_transition(state, dt)
                numerical = np.zeros((5, 5))
                epsilon = 1e-6
                for column in range(5):
                    plus, minus = state.copy(), state.copy()
                    plus[column] += epsilon
                    minus[column] -= epsilon
                    numerical[:, column] = (ct_transition(plus, dt)[0] -
                                             ct_transition(minus, dt)[0]) / (2.0 * epsilon)
                np.testing.assert_allclose(analytic, numerical, atol=2e-8, rtol=2e-6)

    def test_zero_speed_preserves_finite_state_without_inventing_motion(self):
        options = validated_options(self.motion_options)
        state = np.array([2.0, -1.0, 0.0, 0.0, 0.3])
        forecast, covariance = ct_predict(state, np.eye(5), 3.0, options)
        np.testing.assert_array_equal(forecast, state)
        self.assertTrue(np.isfinite(covariance).all())
        self.assertGreaterEqual(np.linalg.eigvalsh(covariance).min(), -1e-10)

    def test_vehicle_turn_is_learned_from_centers(self):
        estimator = MotionEstimator('car', self.motion_options)
        speed, omega = 3.0, 0.2
        radius = speed / omega
        stamp = self.feed(estimator, lambda t: [radius * np.sin(omega * t),
                                                radius * (1.0 - np.cos(omega * t))], 81)
        result = estimator.forecast(stamp, stamp)
        self.assertTrue(result['valid'], result['reason'])
        self.assertTrue(result['yaw_rate_valid'], result['reason'])
        self.assertEqual(result['model'], 'constant_turn_rate_ekf')
        self.assertAlmostEqual(result['yaw_rate'], omega, delta=0.1)
        self.assertAlmostEqual(result['speed'], speed, delta=0.3)
        self.assert_finite_result(result)

    def test_turn_noise_grows_lateral_covariance_during_age_advance(self):
        # At zero nominal turn rate, integrated white angular acceleration has
        # Var(lateral_position) = speed**2 * q_turn * dt**5 / 20. This checks
        # noise entering the position during the interval, not just future steps.
        options = validated_options(dict(self.motion_options,
                                         acceleration_noise_std=1e-12,
                                         turn_acceleration_noise_std=0.3))
        state = np.array([0.0, 0.0, 4.0, 0.0, 0.0])
        covariance = np.zeros((5, 5))
        _, earlier = ct_predict(state, covariance, 0.4, options)
        later_state, later = ct_predict(state, covariance, 0.8, options)
        expected = state[2] ** 2 * options['turn_acceleration_noise_std'] ** 2 * 0.8 ** 5 / 20.0
        self.assertAlmostEqual(later[1, 1], expected, delta=expected * 1e-8)
        self.assertGreater(later[1, 1], earlier[1, 1] * 30.0)
        np.testing.assert_allclose(later_state[:2], [3.2, 0.0], atol=1e-10)
        np.testing.assert_array_equal(state, [0.0, 0.0, 4.0, 0.0, 0.0])
        np.testing.assert_array_equal(covariance, np.zeros((5, 5)))

    def test_pedestrian_turn_is_learned_and_predicts_a_curved_path(self):
        estimator = MotionEstimator('pedestrian', self.motion_options)
        stamp = self.feed(estimator, lambda t: [10.0 * np.sin(0.2 * t),
                                                10.0 * (1.0 - np.cos(0.2 * t))], 81)
        result = estimator.forecast(stamp, stamp)
        self.assertTrue(result['valid'], result['reason'])
        self.assertEqual(result['model'], 'constant_turn_rate_ekf')
        self.assertTrue(result['yaw_rate_valid'], result['reason'])
        self.assertAlmostEqual(result['yaw_rate'], 0.2, delta=0.1)
        points = np.asarray(result['positions_xy'])
        displacements = np.diff(points, axis=0)
        signed_turn = (displacements[:-1, 0] * displacements[1:, 1] -
                       displacements[:-1, 1] * displacements[1:, 0])
        self.assertTrue(np.all(signed_turn > 0.0))
        future_t = 8.0 + 3.0
        expected_end = [10.0 * np.sin(0.2 * future_t), 10.0 * (1.0 - np.cos(0.2 * future_t))]
        np.testing.assert_allclose(points[-1], expected_end, atol=0.75)
        self.assert_finite_result(result)

    def test_advisory_turn_qualification_does_not_disable_curved_forecast(self):
        # Deliberately prevent min_turn_speed qualification. The learned omega
        # must still remain in the primary filter and in the published path.
        estimator = MotionEstimator('bicycle', dict(self.motion_options, min_turn_speed_mps=100.0))
        stamp = self.feed(estimator, lambda t: [15.0 * np.sin(0.2 * t),
                                                15.0 * (1.0 - np.cos(0.2 * t))], 81)
        self.assertIsNotNone(estimator.ct)
        result = estimator.forecast(stamp, stamp)
        self.assertTrue(result['valid'], result['reason'])
        self.assertFalse(result['yaw_rate_valid'])
        self.assertEqual(result['model'], 'constant_turn_rate_ekf')
        self.assertAlmostEqual(result['yaw_rate'], 0.2, delta=0.1)
        delta = np.diff(np.asarray(result['positions_xy']), axis=0)
        self.assertGreater(np.linalg.norm(delta[-1] - delta[0]), 0.05)

    def test_all_six_classes_use_the_same_primary_turn_model(self):
        for class_name in ('car', 'truck', 'bus', 'motorcycle', 'bicycle', 'pedestrian'):
            estimator = MotionEstimator(class_name, self.motion_options)
            stamp = self.feed(estimator, lambda t: [t, 0.0])
            result = estimator.forecast(stamp, stamp)
            self.assertTrue(result['valid'], (class_name, result['reason']))
            self.assertEqual(result['model'], 'constant_turn_rate_ekf')

    def test_stationary_box_yaw_flips_do_not_create_turn_rate(self):
        options = dict(self.tracker_options, motion=self.motion_options)
        tracker = MultiObjectTracker(options)
        identifier = None
        for index in range(31):
            detection = Detection(0, 'car', 0.9,
                                  np.array([0.0, 0.0, 1.0, np.pi if index % 2 else 0.0,
                                            4.0, 2.0, 1.5]))
            track = tracker.update([detection], 100.0 + index * 0.1)[0]
            identifier = track.identifier if identifier is None else identifier
            self.assertEqual(track.identifier, identifier)
        result = track.motion.forecast(103.0, 103.0)
        self.assertTrue(result['valid'], result['reason'])
        self.assertFalse(result['yaw_rate_valid'])
        self.assertAlmostEqual(result['speed'], 0.0)
        self.assertAlmostEqual(result['yaw_rate'], 0.0)
        np.testing.assert_allclose(result['positions_xy'], np.zeros((31, 2)), atol=1e-12)

    def test_age_rejection_disabled_by_default_but_coasting_still_checked(self):
        estimator = MotionEstimator('pedestrian', self.motion_options)
        stamp = self.feed(estimator, lambda t: [t, 0.0])
        self.assertEqual(estimator.options['max_source_age_sec'], 0.0)
        # Keep real observation age, but do not reject on that age by default.
        # Analytic fixture noise/uncertainty settings isolate age from quality.
        old = estimator.forecast(stamp + 0.3, stamp + 1.1)
        self.assertTrue(old['valid'], old['reason'])
        self.assertAlmostEqual(old['observation_age_sec'], 1.1)
        coast = estimator.forecast(stamp + 0.5, stamp + 0.5)
        self.assertFalse(coast['valid'])
        self.assertEqual(coast['reason'], 'coasting_too_long')
        self.assert_finite_result(old)
        self.assert_finite_result(coast)

    def test_explicit_opt_in_age_limit_is_still_supported(self):
        estimator = MotionEstimator('pedestrian', dict(self.motion_options, max_source_age_sec=1.0))
        stamp = self.feed(estimator, lambda t: [t, 0.0])
        result = estimator.forecast(stamp + 0.3, stamp + 1.1)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'measurement_too_old_for_forecast')

    def test_turn_propagation_keeps_full_interval_above_five_seconds(self):
        options = validated_options(self.motion_options)
        state = np.array([0.0, 0.0, 4.0, 0.0, 0.0])
        covariance = np.eye(5) * 0.01
        predicted, predicted_covariance = ct_predict(state, covariance, 6.0, options)
        np.testing.assert_allclose(predicted[:2], [24.0, 0.0], atol=1e-9)
        self.assertTrue(np.isfinite(predicted_covariance).all())
        np.testing.assert_array_equal(state, [0.0, 0.0, 4.0, 0.0, 0.0])
        np.testing.assert_array_equal(covariance, np.eye(5) * 0.01)

    def test_two_observation_warmup_at_nominal_tenth_second(self):
        estimator = MotionEstimator('pedestrian', self.motion_options)
        estimator.observe([0.0, 0.0], 100.0, 0.9)
        self.assertEqual(estimator.forecast(100.0, 100.0)['reason'], 'warming_up')
        estimator.observe([0.0, 0.0], 100.1, 0.9)
        result = estimator.forecast(100.1, 100.1)
        self.assertTrue(result['valid'], result['reason'])
        self.assertEqual(result['recent_matches'], 2)
        self.assertEqual(result['model'], 'constant_turn_rate_ekf')
        self.assertFalse(result['yaw_rate_valid'])

    def test_source_velocity_and_forecast_origin_use_the_same_retained_rate(self):
        estimator = MotionEstimator('car', self.motion_options)
        stamp = self.feed(estimator, lambda t: [15.0 * np.sin(0.2 * t),
                                                15.0 * (1.0 - np.cos(0.2 * t))], 81)
        before = tuple(value.copy() for value in estimator.ct)
        result = estimator.forecast(stamp + 0.2, stamp + 0.6)
        self.assertTrue(result['valid'], result['reason'])
        source, _ = ct_predict(*before, 0.2, estimator.options)
        origin, _ = ct_predict(*before, 0.6, estimator.options)
        end, _ = ct_predict(*before, 3.6, estimator.options)
        np.testing.assert_allclose(result['velocity_xy'], source[2:4], atol=1e-10)
        self.assertAlmostEqual(result['yaw_rate'], source[4])
        np.testing.assert_allclose(result['positions_xy'][0], origin[:2], atol=1e-9)
        np.testing.assert_allclose(result['positions_xy'][-1], end[:2], atol=1e-9)
        for old, current in zip(before, estimator.ct):
            np.testing.assert_array_equal(old, current)

    def test_rate_limit_has_explicit_reason_and_does_not_mutate_on_forecast(self):
        estimator = MotionEstimator('car', self.motion_options)
        stamp = self.feed(estimator, lambda t: [t, 0.0])
        estimator.ct[0][4] = estimator.options['max_abs_yaw_rate_rps'] + 0.1
        before = tuple(value.copy() for value in estimator.ct)
        result = estimator.forecast(stamp, stamp)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'estimated_yaw_rate_out_of_range')
        for old, current in zip(before, estimator.ct):
            np.testing.assert_array_equal(old, current)

    def test_disabled_forecast_uncertainty_limit_preserves_line(self):
        estimator = MotionEstimator('car', dict(self.motion_options, max_forecast_position_std_m=0.0))
        stamp = self.feed(estimator, lambda t: [t, 0.0])
        result = estimator.forecast(stamp, stamp + 6.0)
        self.assertTrue(result['valid'], result['reason'])
        self.assertEqual(len(result['positions_xy']), 31)

    def test_outlier_preserves_accepted_stamp_and_rewarms(self):
        estimator = MotionEstimator('car', self.motion_options)
        stamp = self.feed(estimator, lambda t: [0.0, 0.0])
        estimator.observe([100.0, 0.0], stamp + 0.1, 0.9)
        result = estimator.forecast(stamp + 0.1, stamp + 0.1)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'motion_speed_outlier')
        self.assertEqual(result['last_observation_stamp'], stamp)
        estimator.observe([0.0, 0.0], stamp + 0.2, 0.9)
        self.assertFalse(estimator.forecast(stamp + 0.2, stamp + 0.2)['valid'])
        self.assert_finite_result(result)

    def test_low_confidence_requires_new_recent_evidence(self):
        estimator = MotionEstimator('pedestrian', self.motion_options)
        stamp = self.feed(estimator, lambda t: [0.0, 0.0])
        estimator.observe([0.0, 0.0], stamp + 0.1, 0.1)
        result = estimator.forecast(stamp + 0.1, stamp + 0.1)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'low_confidence')
        self.assertEqual(result['last_observation_stamp'], stamp)
        for index in range(2, 9):
            current = stamp + index * 0.1
            estimator.observe([0.0, 0.0], current, 0.9)
            if index == 2:
                self.assertFalse(estimator.forecast(current, current)['valid'])
        self.assertTrue(estimator.forecast(current, current)['valid'])

    def test_input_gap_rewarms_motion_without_resetting_association_id(self):
        options = dict(self.tracker_options, motion=self.motion_options)
        tracker = MultiObjectTracker(options)
        detection = Detection(0, 'car', 0.9, np.array([0.0, 0.0, 1.0, 0.0, 4.0, 2.0, 1.5]))
        for index in range(11):
            track = tracker.update([detection], 100.0 + index * 0.1)[0]
        identifier = track.identifier
        track = tracker.update([detection], 102.3)[0]
        self.assertEqual(track.identifier, identifier)
        result = track.motion.forecast(102.3, 102.3)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'reacquisition_warming_up')
        for index in range(1, 7):
            stamp = 102.3 + index * 0.1
            track = tracker.update([detection], stamp)[0]
            self.assertEqual(track.identifier, identifier)
        self.assertTrue(track.motion.forecast(stamp, stamp)['valid'])
        track.motion.invalidate_prediction('input_timeout')
        self.assertEqual(track.identifier, identifier)
        invalid = track.motion.forecast(stamp, stamp)
        self.assertFalse(invalid['valid'])
        self.assertEqual(invalid['reason'], 'input_timeout')


if __name__ == '__main__':
    unittest.main(verbosity=2)
