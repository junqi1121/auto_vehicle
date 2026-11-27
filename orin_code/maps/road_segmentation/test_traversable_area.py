"""Regression tests for complete road-area topology and bounded completion."""
from workspace_runtime import activate
ROOT = activate()
from resource_guard import ResourceGuard
GUARD = ResourceGuard({'cpu_threads': 1})
import unittest
import numpy as np
from traversable_area_geometry import reconstruct, trace_rings, signed_area, densify, cell_indices


class CompleteAreaTests(unittest.TestCase):
    def test_pcd_float32_projection_uses_exact_saved_coordinates(self):
        xy = np.asarray([[-57.4, 123.2], [-146.8, 145.6], [.6, -.2]], np.float32)
        origin = np.asarray([-155.6, -146.8], np.float64)
        expected = np.floor((xy.astype(np.float64) - origin) / .2).astype(np.int32)
        np.testing.assert_array_equal(cell_indices(xy, origin, .2), expected)

    def interface(self, mask):
        expected = set()
        for y, x in zip(*np.nonzero(mask)):
            for a, b in (((x, y), (x+1, y)), ((x+1, y), (x+1, y+1)),
                         ((x+1, y+1), (x, y+1)), ((x, y+1), (x, y))):
                if (b, a) in expected:
                    expected.remove((b, a))
                else:
                    expected.add((a, b))
        return expected

    def assert_exact_rings(self, mask):
        observed = set()
        rings = trace_rings(mask)
        for ring in rings:
            np.testing.assert_array_equal(ring[0], ring[-1])
            for a, b in zip(ring[:-1], ring[1:]):
                edge = (tuple(a), tuple(b))
                self.assertNotIn(edge, observed)
                observed.add(edge)
        self.assertEqual(observed, self.interface(mask))
        self.assertAlmostEqual(sum(signed_area(r) for r in rings), float(mask.sum()))
        return rings

    def test_closed_exterior_and_hole(self):
        mask = np.zeros((20, 20), bool); mask[2:18, 2:18] = True
        mask[7:12, 8:13] = False
        rings = self.assert_exact_rings(mask)
        self.assertEqual(len(rings), 2)
        self.assertEqual(sorted(signed_area(r) for r in rings), [-25., 256.])

    def test_diagonal_touch_keeps_components_distinct(self):
        mask = np.eye(6, dtype=bool)
        rings = self.assert_exact_rings(mask)
        self.assertEqual(len(rings), 6)
        self.assertTrue(all(signed_area(r) == 1 for r in rings))

    def test_random_rasters_cover_every_interface_once(self):
        generator = np.random.RandomState(20261101)
        for _ in range(60):
            self.assert_exact_rings(generator.rand(12, 17) > .42)

    def test_synthetic_sampling_gap_filled_without_trimming_blue(self):
        seed = np.zeros((30, 30), bool); seed[4:26, 4:26] = True
        seed[13, 10:17] = False
        none = np.zeros_like(seed)
        result, fill = reconstruct(seed, none, none)
        self.assertTrue(result[13, 10:17].all())
        self.assertTrue(result[seed].all())
        self.assertTrue(fill.any())

    def test_nonroad_ground_hole_is_retained(self):
        seed = np.zeros((30, 30), bool); seed[4:26, 4:26] = True
        seed[13:15, 13:15] = False
        red = np.zeros_like(seed); red[13:15, 13:15] = True
        result, fill = reconstruct(seed, np.zeros_like(seed), red)
        self.assertFalse(result[13:15, 13:15].any())
        self.assertTrue(result[seed].all())

    def test_reviewed_kerb_blocks_filling_but_does_not_delete_blue(self):
        seed = np.zeros((30, 30), bool); seed[4:26, 4:26] = True
        seed[13, 10:17] = False
        barrier = np.zeros_like(seed); barrier[13, :] = True
        result, fill = reconstruct(seed, barrier, np.zeros_like(seed))
        self.assertFalse(result[13, 10:17].any())
        self.assertTrue(result[13, 4:10].all())

    def test_tiny_unsupported_barrier_pinhole_does_not_become_obstacle(self):
        seed = np.zeros((20, 20), bool); seed[3:17, 3:17] = True; seed[10, 10] = False
        barrier = np.zeros_like(seed); barrier[10, 10] = True
        result, fill = reconstruct(seed, barrier, np.zeros_like(seed))
        self.assertTrue(result[10, 10])
        self.assertTrue(fill[10, 10])

    def test_even_tiny_red_supported_hole_is_not_erased(self):
        seed = np.zeros((20, 20), bool); seed[3:17, 3:17] = True; seed[10, 10] = False
        barrier = np.zeros_like(seed); barrier[10, 10] = True
        red = barrier.copy()
        result, fill = reconstruct(seed, barrier, red)
        self.assertFalse(result[10, 10])

    def test_large_empty_region_is_not_convex_hull_filled(self):
        seed = np.zeros((50, 50), bool)
        seed[3:47, 3:8] = True; seed[3:8, 3:47] = True
        seed[3:47, 42:47] = True; seed[42:47, 3:47] = True
        result, fill = reconstruct(seed, np.zeros_like(seed), np.zeros_like(seed))
        self.assertFalse(result[25, 25])
        self.assertTrue(result[seed].all())

    def test_disconnected_blue_islands_are_not_dropped(self):
        seed = np.zeros((50, 50), bool); seed[5:15, 5:15] = True; seed[40, 40] = True
        result, fill = reconstruct(seed, np.zeros_like(seed), np.zeros_like(seed))
        self.assertTrue(result[40, 40])
        self.assertEqual(len(trace_rings(result)), 2)

    def test_densified_ring_remains_closed_with_ten_centimetre_spacing(self):
        mask = np.ones((4, 5), bool)
        for ring in trace_rings(mask):
            xy = ring.astype(float) * .2
            points = densify(xy, .2)
            np.testing.assert_array_equal(points[0], points[-1])
            self.assertLessEqual(np.linalg.norm(np.diff(points, axis=0), axis=1).max(), .10000001)
            self.assertAlmostEqual(signed_area(points), signed_area(xy))


if __name__ == '__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        GUARD.close()
