"""Small guarded synthetic checks: python3 -B test_curved_curb_barrier.py."""
import sys
import time
import unittest

sys.dont_write_bytecode = True
from workspace_runtime import activate

activate()
from resource_guard import GuardConfig, ResourceGuard

GUARD = ResourceGuard(GuardConfig(cpu_threads=1, duty_cycle=.5))
GUARD.wait_if_busy()

import numpy as np
from curved_curb_barrier import project_curved_curb


def rounded_island():
    angles = np.linspace(0.0, -.5 * np.pi, 21)
    arc = np.column_stack((-1.0 + np.cos(angles), 1.0 + np.sin(angles)))
    return np.vstack(([0.0, 4.0], arc, [-4.0, 0.0]))


class CurvedCurbBarrierTests(unittest.TestCase):
    def setUp(self):
        GUARD.wait_if_busy()
        self.started = time.monotonic()

    def tearDown(self):
        GUARD.checkpoint(time.monotonic() - self.started)

    def test_curved_boundary_differs_from_straight_chord(self):
        curve = rounded_island()
        points = np.array([[-.1, 1.5], [.2, 1.5], [-2.0, .3], [-2.0, -.3]])
        result = project_curved_curb(points, curve)
        np.testing.assert_allclose(result["signed_distance"], [.1, -.2, .3, -.3], atol=1e-12)
        self.assertTrue(result["in_range"].all())
        straight = project_curved_curb(points[:1], curve[[0, -1]])
        self.assertLess(straight["signed_distance"][0], 0)
        self.assertGreater(result["signed_distance"][0], 0)

    def test_rounded_arc_road_and_raised_side(self):
        curve = rounded_island()
        angles = np.linspace(-.15, -1.4, 7)
        radial = np.column_stack((np.cos(angles), np.sin(angles)))
        inside = np.array([-1.0, 1.0]) + .8 * radial
        outside = np.array([-1.0, 1.0]) + 1.2 * radial
        result = project_curved_curb(np.vstack((inside, outside)), curve)
        np.testing.assert_allclose(result["signed_distance"][:7], .2, atol=.002)
        np.testing.assert_allclose(result["signed_distance"][7:], -.2, atol=.002)
        self.assertTrue(result["in_range"].all())

    def test_no_infinite_endpoint_extension(self):
        curve = rounded_island()
        points = [[-.2, 4.5], [.2, 4.0], [-4.5, .2], [-4.0, -.2], [0, 4.5]]
        result = project_curved_curb(points, curve)
        np.testing.assert_array_equal(result["in_range"], [False, True, False, True, False])
        np.testing.assert_allclose(result["projected_xy"][[0, 2, 4]], [[0, 4], [-4, 0], [0, 4]])
        self.assertLess(result["raw_segment_t"][0], 0)
        self.assertGreater(result["raw_segment_t"][2], 1)
        self.assertEqual(result["signed_distance"][4], 0)
        tolerant = project_curved_curb(points, curve, endpoint_tolerance=.51)
        self.assertTrue(tolerant["in_range"].all())

    def test_floor_interpolation_has_along_and_right_normal_slopes(self):
        result = project_curved_curb([[2, -.5], [5, .2]], [[0, 0], [4, 0]],
                                    z_road=[1, 1.4], across_slope=[.02, .04])
        np.testing.assert_allclose(result["road_z"], [1.215, 1.492], atol=1e-12)
        np.testing.assert_allclose(result["along_slope"], .1)
        np.testing.assert_allclose(result["across_slope"], [.03, .04])
        np.testing.assert_array_equal(result["in_range"], [True, False])
        np.testing.assert_allclose(result["arclength"], [2, 4])

    def test_rotated_endpoint_caps_and_interior_roundoff(self):
        angle = .731
        rotation = np.array([[np.cos(angle), -np.sin(angle)],
                             [np.sin(angle), np.cos(angle)]])
        origin = np.array([-147.72, -125.67])
        vertices = np.array([[0., 0.], [4., 0.]]) @ rotation.T + origin
        points = np.column_stack((np.linspace(0., 4., 101), np.full(101, .2)))
        points = points @ rotation.T + origin
        result = project_curved_curb(points, vertices)
        self.assertTrue(result["in_range"].all())
        np.testing.assert_allclose(result["signed_distance"], -.2, atol=1e-12)

    def test_barrier_can_veto_union_without_removing_road_or_outside_scope(self):
        # Simulate a final barrier after overlapping broad strips have painted
        # everything blue: the platform is not rescued by its earlier label.
        points = np.array([[-.2, 2], [.2, 2], [-.2, 5], [-2, .2], [-2, -.2]])
        old_blue = np.ones(5, dtype=bool)
        projection = project_curved_curb(points, rounded_island())
        supported_scope = projection["in_range"] & (projection["distance"] < .5)
        corrected = old_blue & ~(supported_scope & (projection["signed_distance"] > 0))
        np.testing.assert_array_equal(corrected, [False, True, True, False, True])
        np.testing.assert_array_equal(old_blue, np.ones(5, dtype=bool))

    def test_empty_batch_and_inputs_unchanged(self):
        vertices = rounded_island()
        original = vertices.copy()
        result = project_curved_curb(np.empty((0, 2)), vertices,
                                    z_road=np.zeros(len(vertices)))
        self.assertEqual(result["projected_xy"].shape, (0, 2))
        self.assertEqual(result["road_z"].shape, (0,))
        np.testing.assert_array_equal(vertices, original)

    def test_invalid_shapes_nonfinite_and_degenerate_vertices_rejected(self):
        invalid = [([[0, 0, 0]], [[0, 0], [1, 0]]),
                   ([[0, np.nan]], [[0, 0], [1, 0]]),
                   ([[0, 0]], [[0, 0]]),
                   ([[0, 0]], [[0, 0], [0, 0]]),
                   ([[0, 0]], [[0, 0], [np.inf, 1]])]
        for points, vertices in invalid:
            with self.subTest(points=points, vertices=vertices), self.assertRaises(ValueError):
                project_curved_curb(points, vertices)
        for kwargs in ({"z_road": [0]}, {"z_road": [0, np.nan]},
                       {"across_slope": .1}, {"endpoint_tolerance": -1},
                       {"endpoint_tolerance": float("nan")},
                       {"z_road": [0, 0], "across_slope": [.1]}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                project_curved_curb([[0, 0]], [[0, 0], [1, 0]], **kwargs)


if __name__ == "__main__":
    try:
        unittest.main(verbosity=2)
    finally:
        GUARD.close()
