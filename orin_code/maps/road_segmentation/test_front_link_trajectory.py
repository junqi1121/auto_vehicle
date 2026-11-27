"""Synthetic checks for sensor-reference conversion and arc-length sampling."""

from pathlib import Path
import tempfile
import time
import unittest

from workspace_runtime import activate

ROOT = activate()
from resource_guard import ResourceGuard


def hand_rotation(yaw, pitch, roll):
    """Independent ROS yaw/pitch/roll matrix, acting on column vectors."""
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)
    rz = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
    ry = np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
    rx = np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]])
    return rz.dot(ry).dot(rx)


class FrontLinkTrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        global np, Rotation, conversion
        cls.guard = ResourceGuard()
        cls.guard.wait_if_busy()
        cls.started = time.monotonic()
        try:
            import numpy as np
            from scipy.spatial.transform import Rotation
            import convert_trajectory_to_front_link as conversion
        except BaseException:
            cls.guard.close()
            raise

    @classmethod
    def tearDownClass(cls):
        try:
            cls.guard.checkpoint(time.monotonic() - cls.started)
        finally:
            cls.guard.close()

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(
            prefix="front_link_test_", dir=str(ROOT / ".cache" / "tmp"))
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def write_pcd(self, name, fields, rows):
        path = self.root / name
        header = (
            "VERSION 0.7\nFIELDS {}\nSIZE {}\nTYPE {}\nCOUNT {}\n"
            "WIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            "POINTS {}\nDATA ascii\n"
        ).format(" ".join(fields), " ".join(["8"] * len(fields)),
                 " ".join(["F"] * len(fields)),
                 " ".join(["1"] * len(fields)), len(rows), len(rows))
        body = "".join(" ".join(format(float(x), ".17g") for x in row) + "\n"
                       for row in rows)
        path.write_text(header + body, encoding="ascii")
        return path

    def write_pose_pair(self, trajectory=None, transformations=None):
        if trajectory is None:
            trajectory = [[0., 0., 1., 0.], [2., 0., 1.5, 1.]]
        if transformations is None:
            transformations = [[0., 0., 1., 0., 0., 0., 0., 100.],
                               [2., 0., 1.5, 1., .1, -.2, .3, 104.]]
        return (
            self.write_pcd("trajectory.pcd", ["x", "y", "z", "intensity"],
                           trajectory),
            self.write_pcd("transformations.pcd",
                           ["x", "y", "z", "intensity", "roll", "pitch", "yaw", "time"],
                           transformations),
        )

    def test_lever_arm_rotates_with_zero_and_ninety_degree_heading(self):
        positions = np.array([[10., 20., 3.], [10., 20., 3.]])
        rotations = Rotation.from_euler("z", [0., 90.], degrees=True)
        relative_rotation = Rotation.from_euler("z", 30., degrees=True)
        transformed, orientation = conversion.transform_poses(
            positions, rotations, relative_rotation, np.array([2., -1., -.5]))
        np.testing.assert_allclose(transformed,
                                   [[12., 19., 2.5], [11., 22., 2.5]], atol=1e-12)
        expected_heading = np.deg2rad([30., 120.])
        np.testing.assert_allclose(orientation.apply([1., 0., 0.]),
                                   np.column_stack((np.cos(expected_heading),
                                                    np.sin(expected_heading), [0., 0.])),
                                   atol=1e-12)

    def test_tf_euler_order_and_inverse_composition_for_tilted_sensor(self):
        # All six angles are nonzero, so swapped Euler fields cannot pass.
        launch = self.root / "tf.launch"
        launch.write_text(
            '<launch>\n'
            '<!-- <node pkg="tf" type="static_transform_publisher" name="old" '
            'args="99 0 0 0 0 0 base_link helios 100" /> -->\n'
            '<node pkg="tf" type="static_transform_publisher" name="lidar" '
            'args="1 2 3 0.4 -0.2 0.3 base_link helios 100" />\n'
            '<node pkg="tf" type="static_transform_publisher" name="front" '
            'args="4 -1 0.5 -0.15 0.25 -0.35 base_link front_link 100" />\n'
            '</launch>\n', encoding="ascii")
        relative_r, relative_t = conversion.read_relative_transform(launch)
        base_lidar_r = hand_rotation(.4, -.2, .3)
        base_front_r = hand_rotation(-.15, .25, -.35)
        base_lidar_t = np.array([1., 2., 3.])
        base_front_t = np.array([4., -1., .5])

        # A front-frame origin and basis vectors must map to the same base-frame
        # points whether passing through helios or using the front extrinsic.
        front_points = np.vstack((np.zeros(3), np.eye(3)))
        lidar_points = relative_r.apply(front_points) + relative_t
        actual_base_points = lidar_points.dot(base_lidar_r.T) + base_lidar_t
        expected_base_points = front_points.dot(base_front_r.T) + base_front_t
        np.testing.assert_allclose(actual_base_points, expected_base_points, atol=1e-12)

        world_lidar_r = Rotation.from_euler("xyz", [[-.4, .3, -.2]])
        world_lidar_matrix = hand_rotation(-.2, .3, -.4)
        world_lidar_t = np.array([[12., -7., 2.]])
        world_front_t, world_front_r = conversion.transform_poses(
            world_lidar_t, world_lidar_r, relative_r, relative_t)
        expected_relative = base_lidar_r.T.dot(base_front_r)
        expected_offset = base_lidar_r.T.dot(base_front_t - base_lidar_t)
        np.testing.assert_allclose(
            world_front_t[0], world_lidar_t[0] + world_lidar_matrix.dot(expected_offset),
            atol=1e-12)
        expected_world_front_matrix = world_lidar_matrix.dot(expected_relative)
        actual_world_front_matrix = world_front_r[0].apply(np.eye(3)).T
        np.testing.assert_allclose(actual_world_front_matrix,
                                   expected_world_front_matrix, atol=1e-12)

        # Recover the original key pose using independent matrix inversion.
        recovered_lidar_matrix = actual_world_front_matrix.dot(expected_relative.T)
        recovered_lidar_t = world_front_t[0] - recovered_lidar_matrix.dot(expected_offset)
        np.testing.assert_allclose(recovered_lidar_matrix, world_lidar_matrix, atol=1e-12)
        np.testing.assert_allclose(recovered_lidar_t, world_lidar_t[0], atol=1e-12)

    def test_xy_arc_length_interpolation_and_slerp_across_heading_wrap(self):
        positions = np.array([[0., 0., 0.], [4., 0., 12.], [4., 3., 15.]])
        times = np.array([100., 108., 120.])
        quaternions = Rotation.from_euler("z", [170., -170., -140.],
                                         degrees=True).as_quat()
        quaternions[2] *= -1  # Equivalent rotation with an inconsistent input sign.
        rows, stations = conversion.resample_poses(
            positions, Rotation.from_quat(quaternions), times, 2.)
        np.testing.assert_allclose(stations, [0., 2., 4., 6., 7.], atol=1e-12)
        np.testing.assert_allclose(rows[:, :4],
                                   [[100., 0., 0., 0.], [104., 2., 0., 6.],
                                    [108., 4., 0., 12.], [116., 4., 2., 14.],
                                    [120., 4., 3., 15.]], atol=1e-12)
        expected_heading = np.deg2rad([170., 180., -170., -150., -140.])
        expected_direction = np.column_stack((np.cos(expected_heading),
                                               np.sin(expected_heading), np.zeros(5)))
        np.testing.assert_allclose(Rotation.from_quat(rows[:, 4:]).apply([1., 0., 0.]),
                                   expected_direction, atol=1e-12)
        np.testing.assert_allclose(np.linalg.norm(rows[:, 4:], axis=1), 1., atol=1e-12)
        self.assertTrue(np.all(np.sum(rows[:-1, 4:] * rows[1:, 4:], axis=1) >= 0.))
        self.assertTrue(np.all(np.diff(rows[:, 0]) > 0.))

    def test_endpoint_is_kept_once_for_exact_and_partial_intervals(self):
        for length, expected in [(4., [0., 2., 4.]), (5., [0., 2., 4., 5.]),
                                 (1., [0., 1.])]:
            with self.subTest(length=length):
                positions = np.array([[0., 0., 0.], [length, 0., 0.]])
                rotations = Rotation.from_euler("z", [0., .5])
                rows, stations = conversion.resample_poses(
                    positions, rotations, np.array([1., 5.]), 2.)
                np.testing.assert_allclose(stations, expected, atol=1e-12)
                self.assertEqual(np.count_nonzero(stations == length), 1)
                np.testing.assert_allclose(rows[-1, :4], [5., length, 0., 0.], atol=1e-12)
                np.testing.assert_allclose(Rotation.from_quat(rows[-1, 4:]).apply([1., 0., 0.]),
                                           [np.cos(.5), np.sin(.5), 0.], atol=1e-12)

    def test_nonincreasing_or_nonfinite_time_is_rejected(self):
        positions = np.array([[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]])
        rotations = Rotation.from_euler("z", [0., 0., 0.])
        for times in [[10., 10., 12.], [10., 9., 12.], [10., np.nan, 12.],
                      [10., 11., np.inf]]:
            with self.subTest(times=times):
                with self.assertRaises(ValueError):
                    conversion.resample_poses(positions, rotations, np.array(times), .5)

    def test_zero_xy_segment_is_rejected_even_when_height_changes(self):
        positions = np.array([[0., 0., 0.], [0., 0., 1.], [2., 0., 1.]])
        with self.assertRaises(ValueError):
            conversion.resample_poses(positions, Rotation.from_euler("z", [0., .2, .4]),
                                      np.array([1., 2., 3.]), .5)

    def test_invalid_spacing_is_rejected(self):
        for spacing in [0., -.1, np.nan, np.inf]:
            with self.subTest(spacing=spacing):
                with self.assertRaises(ValueError):
                    conversion.resample_poses(np.array([[0., 0., 0.], [1., 0., 0.]]),
                                              Rotation.from_euler("z", [0., 0.]),
                                              np.array([1., 2.]), spacing)

    def test_reference_density_uses_mean_xy_distance(self):
        path = self.root / "reference.txt"
        np.savetxt(str(path), [[1., 0., 0., 0., 0., 0., 0., 1.],
                              [2., 3., 4., 12., 0., 0., 0., 1.],
                              [3., 3., 6., 16., 0., 0., 0., 1.]], fmt="%.9f")
        self.assertAlmostEqual(conversion.reference_spacing(path), 3.5, places=12)

    def test_matching_pcd_poses_preserve_positions_rpy_and_time(self):
        positions, rotations, times = conversion.load_key_poses(*self.write_pose_pair())
        np.testing.assert_allclose(positions, [[0., 0., 1.], [2., 0., 1.5]], atol=1e-12)
        np.testing.assert_allclose(times, [100., 104.], atol=1e-12)
        np.testing.assert_allclose(rotations[0].apply(np.eye(3)), np.eye(3), atol=1e-12)
        np.testing.assert_allclose(rotations[1].apply(np.eye(3)).T,
                                   hand_rotation(.3, -.2, .1), atol=1e-12)

    def test_pcd_position_index_and_count_mismatches_are_rejected(self):
        invalid_trajectories = {
            "position": [[0., 0., 1., 0.], [2.25, 0., 1.5, 1.]],
            "index": [[0., 0., 1., 1.], [2., 0., 1.5, 0.]],
            "count": [[0., 0., 1., 0.]],
        }
        for label, trajectory in invalid_trajectories.items():
            with self.subTest(mismatch=label):
                with self.assertRaises(ValueError):
                    conversion.load_key_poses(*self.write_pose_pair(trajectory=trajectory))


if __name__ == "__main__":
    unittest.main()
