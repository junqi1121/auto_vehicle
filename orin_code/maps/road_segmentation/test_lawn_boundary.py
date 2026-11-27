#!/usr/bin/env python3
"""Regress the photographed lawn failure without encoding measured trace points."""
from workspace_runtime import activate
ROOT = activate()
import unittest
from resource_guard import ResourceGuard


def rectangle(x0, x1, y0, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def test_config():
    # A road runs west/east below Y=1; a real north opening spans X=(-1,1).
    return {
        'scope_polygon_xy': rectangle(-6, 6, -3, 6),
        'lawn_regions': [
            {'name': 'west_bed', 'polygon_xy': rectangle(-6, -1, 1, 6),
             'physical_curb_polylines_xy': [[[-6, 1], [-1, 1]]],
             'boundary_margin_m': .15},
            {'name': 'east_bed', 'polygon_xy': rectangle(1, 6, 1, 6),
             'physical_curb_polylines_xy': [[[1, 1], [6, 1]]],
             'boundary_margin_m': .15},
        ],
    }


class LawnBoundaryTests(unittest.TestCase):
    def apply(self, points, before=None, config=None):
        import numpy as np
        from lawn_boundary import apply_lawn_boundary
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        if before is None:
            before = np.full(len(points), 2, dtype=np.uint8)
        else:
            before = np.asarray(before, dtype=np.uint8)
        return apply_lawn_boundary(points, before, config or test_config())

    def test_flat_equal_lower_and_higher_lawn_are_not_road(self):
        after, reason, region, scope = self.apply([
            [-3, 3, 0], [-3, 3, -.2], [-3, 3, 2], [3, 3, -.1]])
        self.assertEqual(after.tolist(), [1, 1, 1, 1])
        self.assertEqual(reason.tolist(), [1, 1, 1, 1])
        self.assertEqual(region.tolist(), [1, 1, 1, 2])
        self.assertTrue(scope.all())

    def test_main_pavement_and_real_north_opening_preserved(self):
        after, reason, _, _ = self.apply([
            [-4, 0, 0], [0, 0, 0], [4, 0, 0],
            [0, 1, 0], [0, 3, -.1], [0, 5.9, -.2]])
        self.assertEqual(after.tolist(), [2] * 6)
        self.assertFalse(reason.any())

    def test_physical_curb_band_is_unknown_on_both_sides(self):
        after, reason, _, _ = self.apply([
            [-3, .9, 0], [-3, 1, .05], [-3, 1.1, .1],
            [-3, .8, 0], [-3, 1.2, 0]])
        self.assertEqual(after.tolist(), [0, 0, 0, 2, 1])
        self.assertEqual(reason.tolist(), [2, 2, 2, 0, 1])

    def test_finite_chain_and_scope_do_not_extend_to_openings_or_beyond_patch(self):
        after, reason, _, scope = self.apply([
            [-.9, 1.02, 0], [.9, 1.02, 0],
            [-6.1, 1.02, 0], [6.1, 1.02, 0],
            [-3, 6.1, 0], [-3, -3.1, 0]])
        self.assertEqual(after.tolist(), [2] * 6)
        self.assertEqual(scope.tolist(), [True, True, False, False, False, False])
        self.assertFalse(reason.any())

    def test_existing_unknown_and_nonroad_are_not_relabelled(self):
        after, reason, region, _ = self.apply([
            [-3, 3, 0], [-3, 3, -.1], [-3, 1, .05], [-3, 1, .05]],
            [0, 1, 0, 1])
        self.assertEqual(after.tolist(), [0, 1, 0, 1])
        self.assertFalse(reason.any())
        self.assertFalse(region.any())

    def test_explicit_paving_protection_overrides_both_interior_and_curb(self):
        cfg = test_config()
        cfg['protected_paved_polygons_xy'] = [rectangle(2, 3, .8, 4)]
        after, reason, _, _ = self.apply([[2.5, 1, 0], [2.5, 3, 0]], config=cfg)
        self.assertEqual(after.tolist(), [2, 2])
        self.assertFalse(reason.any())

    def test_uncertain_boundary_wins_over_planted_interior(self):
        cfg = test_config()
        cfg['lawn_regions'][0]['uncertain_boundary_polygons_xy'] = [rectangle(-4, -2, 2, 3)]
        after, reason, _, _ = self.apply([[-3, 2.5, 0], [-3, 4, 0]], config=cfg)
        self.assertEqual(after.tolist(), [0, 1])
        self.assertEqual(reason.tolist(), [2, 1])

    def test_idempotence_and_empty_input(self):
        points = [[-3, 3, 0], [-3, 1, .05], [0, 3, 0], [8, 3, 0]]
        first, _, _, _ = self.apply(points)
        second, reason, _, _ = self.apply(points, first)
        self.assertEqual(first.tolist(), second.tolist())
        self.assertFalse(reason.any())
        for array in self.apply([]):
            self.assertEqual(len(array), 0)


if __name__ == '__main__':
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        unittest.main(verbosity=2)
