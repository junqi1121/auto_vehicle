"""Small semantic-boundary regressions for local continuous-surface labels."""
import time
import unittest

from workspace_runtime import activate
activate()
from resource_guard import ResourceGuard
guard = ResourceGuard({'cpu_threads': 1})
guard.wait_if_busy()

import numpy as np
from continuous_surface_mesh import TriangleSurfaceIndex
from refine_surface_continuity import classify_local, coverage_review


class SmallBatchGuard:
    def checkpoint(self, _elapsed):
        guard.check_stop()


def settings():
    return {'road_polygon_xy': [[-2., -2.], [2., -2.], [2., 2.], [-2., 2.]],
            'scope_polygon_xy': [[-4., -4.], [4., -4.], [4., 4.], [-4., 4.]],
            'curb_inset_m': .20, 'height_tolerance_m': .065,
            'existing_blue_reject_tolerance_m': .12,
            'verified_curb_polylines_nonroad_right': []}


def floor_index():
    return TriangleSurfaceIndex(np.array([
        [[-8., -8., 0.], [8., -8., 0.], [8., 8., 0.]],
        [[-8., -8., 0.], [8., 8., 0.], [-8., 8., 0.]],
    ]))


def classify(xyz, before, config=None):
    points = np.asarray(xyz, dtype=float)
    labels = np.asarray(before, dtype=np.uint8)
    result = classify_local(points, labels, floor_index(),
                            settings() if config is None else config, SmallBatchGuard())
    after, reason = result[:2]
    np.testing.assert_array_equal(after != labels, reason > 0)
    return result


class LocalSurfaceClassifierTests(unittest.TestCase):
    def setUp(self):
        guard.wait_if_busy()
        self.began = time.monotonic()

    def tearDown(self):
        guard.checkpoint(time.monotonic()-self.began)

    def test_only_measured_floor_gets_blue_and_elevated_objects_stay_red(self):
        xyz = [[0., 0., 0.], [1., 0., .30], [-1., 0., .30],
               [0., 1., -.30], [0., -1., .08]]
        before = [0, 1, 2, 2, 0]
        after, reason = classify(xyz, before)[:2]
        np.testing.assert_array_equal(after, [2, 1, 1, 0, 0])
        np.testing.assert_array_equal(reason, [1, 0, 4, 5, 0])

    def test_outside_conservative_footprint_never_adds_or_revokes_without_curb(self):
        xyz = [[-2.5, 0., 0.], [2.5, 0., 0.], [-2.5, 1., 0.],
               [2.5, 1., .30], [1.9, 0., 0.]]
        before = [0, 1, 2, 2, 2]
        after, reason = classify(xyz, before)[:2]
        np.testing.assert_array_equal(after, before)
        self.assertFalse(reason.any())

    def test_verified_signed_curb_vetoes_old_blue_and_marks_boundary_unknown(self):
        config = settings()
        # Walking north puts the physical nonroad side east/right of x=2.
        config['verified_curb_polylines_nonroad_right'] = [[[2., -2.], [2., 2.]]]
        xyz = [[2.5, 0., .15], [1.9, 0., 0.], [1.7, 0., 0.],
               [-2.5, 0., 0.], [2.5, 2.5, 0.], [1.9, .5, 0.]]
        before = [2, 2, 2, 2, 2, 0]
        after, reason = classify(xyz, before, config)[:2]
        np.testing.assert_array_equal(after, [1, 0, 2, 2, 2, 0])
        np.testing.assert_array_equal(reason, [2, 3, 0, 0, 0, 0])

    def test_all_labels_outside_hard_scope_remain_identical(self):
        config = settings()
        config['scope_polygon_xy'] = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]]
        config['verified_curb_polylines_nonroad_right'] = [[[2., -2.], [2., 2.]]]
        xyz = [[1.5, 0., 0.], [1.5, .1, .50], [2.5, 0., .15],
               [1.9, 0., 0.], [-1.5, 0., -.30], [0., 0., 0.]]
        before = np.array([0, 2, 2, 2, 2, 0], dtype=np.uint8)
        after, reason, _, _, scope, _ = classify(xyz, before, config)
        np.testing.assert_array_equal(scope, [False, False, False, False, False, True])
        np.testing.assert_array_equal(after[~scope], before[~scope])
        self.assertFalse(reason[~scope].any())
        self.assertEqual(after[-1], 2)

    def test_wider_verified_curb_veto_reaches_old_blue_ray_but_is_bounded(self):
        config = settings()
        config['scope_polygon_xy'] = [[-8., -8.], [8., -8.], [8., 8.], [-8., 8.]]
        config['verified_curb_polylines_nonroad_right'] = [[[2., -2.], [2., 2.]]]
        # A leaked ray reaches four metres into the raised side. The default
        # local band must stay backward compatible; a reviewed wider band can
        # remove it without changing points even farther away or on the left.
        xyz = [[6., 0., .15], [6.1, 0., .15], [-2.5, 0., .15]]
        before = [2, 2, 2]
        default_after, default_reason = classify(xyz, before, config)[:2]
        np.testing.assert_array_equal(default_after, before)
        self.assertFalse(default_reason.any())
        config['max_boundary_distance_m'] = 4.
        after, reason = classify(xyz, before, config)[:2]
        np.testing.assert_array_equal(after, [1, 2, 2])
        np.testing.assert_array_equal(reason, [2, 0, 0])

    def test_wider_band_does_not_extend_finite_curb_across_open_branch(self):
        config = settings()
        config['scope_polygon_xy'] = [[-8., -8.], [8., -8.], [8., 8.], [-8., 8.]]
        config['verified_curb_polylines_nonroad_right'] = [[[2., -2.], [2., 2.]]]
        config['max_boundary_distance_m'] = 6.
        # Points beyond the observed endpoint caps can be another road branch.
        # Increasing the side-veto distance must not turn the curve infinite.
        xyz = [[5., 3., 0.], [5., -3., 0.], [5., 0., .15], [5., 3.5, 0.]]
        before = [2, 2, 2, 0]
        after, reason = classify(xyz, before, config)[:2]
        np.testing.assert_array_equal(after, [2, 2, 1, 0])
        np.testing.assert_array_equal(reason, [0, 0, 2, 0])

    def test_coverage_uses_the_current_scene_and_excludes_elevated_points(self):
        config = settings()
        config['review_fan_bounds'] = [-.2, .2, -.2, .2]
        points = np.array([[0., 0., 0.], [1., 0., 0.], [.1, 0., .2]])
        before = np.array([0, 2, 0], dtype=np.uint8)
        after = np.array([2, 2, 0], dtype=np.uint8)
        report = coverage_review(points, before, after, np.zeros(3),
                                 np.ones(3, dtype=bool), np.ones(3), config)
        local = report['reported_radial_fan']
        self.assertEqual(local['measured_floor_points'], 1)
        self.assertEqual(local['before_blue'], 0)
        self.assertEqual(local['after_blue'], 1)
        self.assertEqual(local['after_floor_cells_without_blue'], 0)
        self.assertEqual(report['measured_road_interior']['measured_floor_points'], 2)

    def test_unobserved_connection_limits_additions_without_vetoing_old_road(self):
        config = settings()
        config['uncertain_curb_polylines_nonroad_right'] = [[[2., -.5], [2., .5]]]
        config['uncertain_curb_inset_m'] = .4
        xyz = [[1.7, 0., 0.], [1.7, .1, 0.], [1.5, 0., 0.],
               [1.7, 1., 0.], [1.7, .3, .30]]
        before = [0, 2, 0, 0, 2]
        after, reason = classify(xyz, before, config)[:2]
        # New road is withheld near the unknown connection, while prior road
        # survives. An elevated old point still fails the separate height check.
        np.testing.assert_array_equal(after, [0, 2, 2, 2, 1])
        np.testing.assert_array_equal(reason, [0, 0, 1, 1, 4])

    def test_reviewed_platform_uncertainty_is_local_and_does_not_invent_nonroad(self):
        config = settings()
        config['scope_polygon_xy'] = [[-8., -8.], [8., -8.], [8., 8.], [-8., 8.]]
        reviewed = [[2., -.5], [2., .5]]
        unreviewed = [[-2., .5], [-2., -.5]]
        config['uncertain_curb_polylines_nonroad_right'] = [reviewed, unreviewed]
        config['reviewed_uncertain_platform_connections_nonroad_right'] = [reviewed]
        config['uncertain_platform_review_distance_m'] = 2.5
        xyz = [[2.5, 0., .15], [1.7, 0., 0.], [2.5, 1.5, 0.],
               [-2.5, 0., .15], [4.6, 0., .15], [2.5, .2, .15],
               [2.5, .3, .15]]
        before = [2, 2, 2, 2, 2, 1, 0]
        after, reason = classify(xyz, before, config)[:2]
        np.testing.assert_array_equal(after, [0, 2, 2, 2, 2, 1, 0])
        np.testing.assert_array_equal(reason, [6, 0, 0, 0, 0, 0, 0])
        # Independent confirmed curb evidence retains priority over uncertainty.
        config['verified_curb_polylines_nonroad_right'] = [reviewed]
        after, reason = classify(xyz, before, config)[:2]
        self.assertEqual(after[0], 1)
        self.assertEqual(reason[0], 2)

    def test_each_reviewed_connection_keeps_its_own_spatial_limit(self):
        config = settings()
        config['scope_polygon_xy'] = [[-8., -8.], [8., -8.], [8., 8.], [-8., 8.]]
        config['reviewed_uncertain_platform_connections_nonroad_right'] = [
            [[2., -.5], [2., .5]], [[-2., .5], [-2., -.5]]]
        config['uncertain_platform_review_distances_m'] = [3.2, 2.5]
        xyz = [[5., 0., .15], [-5., 0., .15], [5.3, 0., .15]]
        after, reason = classify(xyz, [2, 2, 2], config)[:2]
        np.testing.assert_array_equal(after, [0, 2, 2])
        np.testing.assert_array_equal(reason, [6, 0, 0])
        config['uncertain_platform_review_distances_m'] = [3.2]
        with self.assertRaisesRegex(ValueError, 'one review distance'):
            classify(xyz, [2, 2, 2], config)


if __name__ == '__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        guard.close()
