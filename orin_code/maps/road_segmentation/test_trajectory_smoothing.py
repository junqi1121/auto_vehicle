"""Behavioral checks for front-reference vehicle path smoothing."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trajectory_smoothing import smooth_trajectory


def front_rows(rear, rpy, times=None):
    rotation = Rotation.from_euler("xyz", rpy)
    if times is None:
        times = np.arange(len(rear), dtype=float)
    return np.column_stack((times, rear + rotation.apply([2.9, 0.0, 0.0]),
                            rotation.as_quat()))


class TrajectorySmoothingTests(unittest.TestCase):
    def test_noisy_straight_motion_preserves_timing_endpoints_and_reduces_wobble(self):
        s = np.linspace(0, 100, 101)
        rear = np.column_stack((s, 0.025 * np.sin(2.1 * s),
                                0.01 * s + 0.02 * np.sin(s)))
        rpy = np.column_stack((0.002 * np.sin(s), -0.01 + 0.002 * np.cos(s),
                              0.005 * np.sin(s)))
        source = front_rows(rear, rpy, 1000 + s ** 1.1)
        snapshot = source.copy()
        result, report, diag = smooth_trajectory(source)
        np.testing.assert_array_equal(source, snapshot)
        np.testing.assert_array_equal(result[:, 0], source[:, 0])
        np.testing.assert_array_equal(result[[0, -1], 1:4], source[[0, -1], 1:4])
        angle_error = (Rotation.from_quat(source[[0, -1], 4:]).inv()
                       * Rotation.from_quat(result[[0, -1], 4:])).as_rotvec()
        self.assertLess(np.max(abs(angle_error)), 1e-12)
        self.assertLess(report["after"]["curvature_change_rms_per_m"],
                        report["before"]["curvature_change_rms_per_m"] * 0.25)
        self.assertLessEqual(report["maximum_xy_displacement_m"], 0.5)
        np.testing.assert_allclose(np.linalg.norm(result[:, 4:], axis=1), 1.0, atol=1e-12)
        self.assertTrue(np.all(np.sum(result[:-1, 4:] * result[1:, 4:], axis=1) >= 0))
        self.assertEqual(diag["source_s"].shape, (len(source),))

    def test_turn_uses_base_tangent_and_full_pitch_for_front_offset(self):
        theta = np.linspace(np.deg2rad(70), np.deg2rad(280), 151)
        rear = np.column_stack((20 * np.cos(theta), 20 * np.sin(theta),
                                0.01 * np.arange(len(theta))))
        rpy = np.column_stack((0.015 * np.ones(len(theta)),
                              0.035 * np.ones(len(theta)), theta + np.pi / 2))
        source = front_rows(rear, rpy)
        # Mixed source quaternion signs must not produce a heading discontinuity.
        source[::2, 4:] *= -1
        result, report, diag = smooth_trajectory(source)
        rotation = Rotation.from_quat(result[:, 4:])
        reconstructed_front = diag["smooth_rear"] + rotation.apply([2.9, 0.0, 0.0])
        np.testing.assert_allclose(reconstructed_front, result[:, 1:4], atol=1e-12)
        self.assertLess(np.max(abs(np.diff(diag["smooth_rpy"][:, 2]))), 0.1)
        interior = slice(15, -15)
        tangent = np.gradient(diag["dense_rear"][:, :2], diag["dense_s"], axis=0)
        heading = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
        yaw_error = np.angle(np.exp(1j * (heading - diag["dense_yaw"])))
        self.assertLess(np.max(abs(yaw_error[interior])), 2e-4)
        # Front tangent differs from vehicle yaw by about atan(offset/radius).
        front_tangent = np.gradient(diag["dense_front"][:, :2], diag["dense_s"], axis=0)
        front_heading = np.arctan2(front_tangent[:, 1], front_tangent[:, 0])
        mismatch = np.angle(np.exp(1j * (front_heading - diag["dense_yaw"])))
        self.assertGreater(np.median(abs(mismatch[interior])), 0.1)
        self.assertLessEqual(report["maximum_xy_displacement_m"], 0.5)

    def test_short_four_pose_path_keeps_endpoints(self):
        rear = np.array([[0., 0., 0.], [0.1, 0., 0.], [0.2, 0., 0.], [0.3, 0., 0.]])
        source = front_rows(rear, np.zeros_like(rear))
        result, report, _ = smooth_trajectory(source)
        np.testing.assert_allclose(result, source, atol=1e-12)
        self.assertLess(report["endpoint_correction_extent_m"], 0.11)

    def test_incompatible_tight_bound_fails_explicitly(self):
        s = np.arange(31, dtype=float)
        rear = np.column_stack((s, 0.1 * np.sin(s), np.zeros_like(s)))
        source = front_rows(rear, np.zeros_like(rear))
        with self.assertRaisesRegex(ValueError, "cannot satisfy"):
            smooth_trajectory(source, max_deviation=1e-6)

    def test_displacement_bound_selects_a_less_aggressive_candidate(self):
        s = np.linspace(0, 100, 101)
        rear = np.column_stack((s, 0.4 * np.sin(s / 3) + 0.025 * np.sin(2 * s),
                                np.zeros_like(s)))
        yaw = np.arctan(0.4 / 3 * np.cos(s / 3))
        source = front_rows(rear, np.column_stack((s * 0, s * 0, yaw)))
        result, report, _ = smooth_trajectory(source, max_deviation=0.2)
        displacement = np.linalg.norm(result[:, 1:3] - source[:, 1:3], axis=1)
        self.assertLessEqual(displacement.max(), 0.2)
        self.assertLess(report["selected_xy_residual_rms_m_per_axis"], 0.06)
        self.assertGreater(len(report["candidates"]), 1)
        self.assertAlmostEqual(report["maximum_xy_displacement_m"], displacement.max())

    def test_invalid_time_and_degenerate_arc_are_rejected(self):
        rear = np.column_stack((np.arange(5, dtype=float), np.zeros((5, 2))))
        source = front_rows(rear, np.zeros_like(rear))
        source[2, 0] = source[1, 0]
        with self.assertRaisesRegex(ValueError, "timestamps"):
            smooth_trajectory(source)
        source = front_rows(rear, np.zeros_like(rear))
        source[2, 1:4] = source[1, 1:4]
        with self.assertRaisesRegex(ValueError, "degenerate"):
            smooth_trajectory(source)


if __name__ == "__main__":
    unittest.main()
