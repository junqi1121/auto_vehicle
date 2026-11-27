#!/usr/bin/env python3
"""Independent road, occlusion, vehicle, and provenance regression cases."""
from workspace_runtime import activate
ROOT = activate()
import unittest
from resource_guard import ResourceGuard


def config():
    return dict(left_x_from_y=[.075, -3.], right_x_from_y=[.075, 3.],
                y_range=[0., 8.], curb_inset_m=.15, ground_tolerance_m=.055)


def ground_height(xy):
    import numpy as np
    xy = np.asarray(xy)
    u = xy[:, 0]-.075*xy[:, 1]
    return .7+.015*u+.012*xy[:, 1]-.009*u*u+.001*u*xy[:, 1]


def observed_ground():
    import numpy as np
    u, y = np.meshgrid(np.arange(-2.6, 2.61, .2), np.arange(-3., 11.01, .25))
    xy = np.column_stack((u.ravel()+.075*y.ravel(), y.ravel()))
    return np.column_stack((xy, ground_height(xy)))


class FlatSurface:
    def predict(self, xy):
        import numpy as np
        return np.zeros(len(xy))


class ParkedRoadModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from parked_road_surface import ParkedRoadSurface
        cls.ground = observed_ground()
        cls.surface = ParkedRoadSurface(cls.ground, np.full(len(cls.ground), 2),
                                       np.zeros(len(cls.ground), bool), config())

    def test_centerline_projection_preserves_crossfall(self):
        import numpy as np
        from parked_road_surface import road_coordinates
        xy = np.array([[-1.7, 4.], [.3, 4.], [2.3, 4.]])
        u, left, right = road_coordinates(xy, config())
        np.testing.assert_allclose(u, [-2., 0., 2.], atol=1.e-12)
        np.testing.assert_allclose(left, -2.7)
        np.testing.assert_allclose(right, 3.3)

    def test_fitted_camber_and_grade_match_observed_road(self):
        import numpy as np
        xy = np.array([[-1.7, 1.], [.43, 3.1], [2.1, 4.7], [-1.2, 7.3]])
        np.testing.assert_allclose(self.surface.predict(xy), ground_height(xy), atol=.003)

    def test_height_prediction_is_continuous_at_station_seams(self):
        import numpy as np
        for y in [2., 4., 6.]:
            xy = np.array([[1.5, y-1.e-6], [1.5, y+1.e-6]])
            z = self.surface.predict(xy)
            self.assertLess(abs(float(z[1]-z[0])), 1.e-5)

    def test_prediction_is_invariant_to_query_partition(self):
        import numpy as np
        xy = np.array([[.2, .2], [1., 2.9], [-1., 4.1], [1.7, 6.4]])
        split = np.r_[self.surface.predict(xy[:1]), self.surface.predict(xy[1:])]
        np.testing.assert_allclose(self.surface.predict(xy), split)

    def test_car_roof_does_not_pull_ground_model_up(self):
        import numpy as np
        from parked_road_surface import ParkedRoadSurface
        roof = self.ground[(self.ground[:, 0] > .5) & (self.ground[:, 1] > 2.) & (self.ground[:, 1] < 6.)].copy()
        roof[:, 2] += 1.2
        points = np.r_[self.ground, roof]
        labels = np.r_[np.full(len(self.ground), 2), np.ones(len(roof))]
        model = ParkedRoadSurface(points, labels, np.zeros(len(points), bool), config())
        xy = np.array([[1.4, 3.7], [1.7, 5.]])
        np.testing.assert_allclose(model.predict(xy), ground_height(xy), atol=.003)

    def test_fully_occluded_ground_is_model_only_not_a_measured_recovery(self):
        import numpy as np
        from parked_road_surface import ParkedRoadSurface, measured_ground_candidates
        hidden = ((self.ground[:, 0] > .6) & (self.ground[:, 0] < 2.) &
                  (self.ground[:, 1] > 2.5) & (self.ground[:, 1] < 5.5))
        roof = self.ground[hidden].copy(); roof[:, 2] += 1.2
        points = np.r_[self.ground[~hidden], roof]
        labels = np.r_[np.full((~hidden).sum(), 2), np.ones(len(roof))]
        model = ParkedRoadSurface(points, labels, np.zeros(len(points), bool), config())
        selected, floor, candidates, diagnostics = measured_ground_candidates(points, labels, model, config())
        self.assertEqual(len(selected), len(points))
        self.assertFalse(selected.any())
        self.assertEqual(len(candidates), 0)
        np.testing.assert_allclose(model.predict([[1.2, 4.]]), ground_height([[1.2, 4.]]), atol=.003)

    def test_finite_corridor_and_curb_inset_are_enforced(self):
        from parked_road_surface import inside_road
        xy = [[.3, 4.], [-2.6, 4.], [3.2, 4.], [0., -.01], [.6, 8.01], [.6, 8.]]
        self.assertEqual(inside_road(xy, config()).tolist(), [True, False, False, False, False, True])


class MeasuredGroundSupportTests(unittest.TestCase):
    def flat_grid(self):
        import numpy as np
        x, y = np.meshgrid(np.arange(-.3, .301, .06), np.arange(3.7, 4.301, .06))
        return np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))

    def evaluate(self, points, labels):
        import numpy as np
        from parked_road_surface import measured_ground_candidates
        return measured_ground_candidates(np.asarray(points), np.asarray(labels), FlatSurface(), config())

    def test_measured_ground_with_horizontal_support_can_be_recovered(self):
        import numpy as np
        ground = self.flat_grid()
        points = np.r_[ground, [[.015, 4.015, .018]]]
        selected, _, _, _ = self.evaluate(points, np.r_[np.full(len(ground), 2), 1])
        self.assertTrue(selected[-1])
        self.assertFalse(selected[:-1].any())

    def test_height_alone_never_paints_car_roof_blue(self):
        import numpy as np
        ground = self.flat_grid()
        roof = ground.copy(); roof[:, 2] = 1.2
        selected, _, candidates, _ = self.evaluate(np.r_[ground, roof], np.r_[np.full(len(ground), 2), np.ones(len(roof))])
        self.assertFalse(selected.any())
        self.assertEqual(len(candidates), 0)

    def test_near_floor_vertical_vehicle_panel_is_not_ground(self):
        import numpy as np
        y, z = np.meshgrid(np.arange(3.8, 4.201, .025), np.arange(0., .251, .025))
        panel = np.column_stack((np.zeros(y.size), y.ravel(), z.ravel()))
        selected, _, candidates, _ = self.evaluate(panel, np.ones(len(panel)))
        self.assertGreater(len(candidates), 0)
        self.assertFalse(selected.any())

    def test_isolated_low_return_without_plane_support_is_not_ground(self):
        selected, _, candidates, _ = self.evaluate([[0., 4., .02]], [1])
        self.assertEqual(len(candidates), 1)
        self.assertFalse(selected.any())

    def test_observed_points_outside_curbs_are_not_promoted(self):
        import numpy as np
        ground = self.flat_grid(); ground[:, 0] += 3.6
        selected, _, candidates, _ = self.evaluate(ground, np.ones(len(ground)))
        self.assertFalse(selected.any())
        self.assertEqual(len(candidates), 0)


class LabelAndDeletionProvenanceTests(unittest.TestCase):
    def update(self, points, before, old, added, floor=None):
        import numpy as np
        from parked_road_surface import update_local_labels_and_removal
        p = np.asarray(points)
        if floor is None:
            floor = np.zeros(len(p))
        return update_local_labels_and_removal(p, np.asarray(before, dtype=np.uint8),
                                             np.asarray(old, bool), np.asarray(added, bool),
                                             np.asarray(floor), config())

    def test_only_confirmed_original_ground_is_restored_from_old_removal(self):
        after, removed, _ = self.update([[0., 4., .01], [.1, 4., 1.2]], [1, 1], [True, True], [True, False])
        self.assertEqual(after.tolist(), [2, 1])
        self.assertEqual(removed.tolist(), [False, True])

    def test_legacy_mask_and_labels_outside_corridor_remain_unchanged(self):
        after, removed, inside = self.update([[4., 4., .0], [-4., 4., 1.], [0., -1., .0], [0., 9., .0]],
                                             [1, 0, 2, 1], [True, False, False, True], [True, True, True, True])
        self.assertFalse(inside.any())
        self.assertEqual(after.tolist(), [1, 0, 2, 1])
        self.assertEqual(removed.tolist(), [True, False, False, True])

    def test_existing_blue_is_never_removed_or_relabelled(self):
        after, removed, _ = self.update([[0., 4., 0.], [0., 4., 1.], [0., 4., 2.]],
                                        [2, 2, 2], [False]*3, [False]*3)
        self.assertEqual(after.tolist(), [2]*3)
        self.assertFalse(removed.any())

    def test_red_objects_are_removed_inside_band_without_isolation_requirement(self):
        after, removed, _ = self.update([[0., 4., .2], [.01, 4., .3], [.02, 4., 1.6], [.03, 4., 1.8]],
                                        [1, 1, 0, 1], [False]*4, [False]*4)
        self.assertEqual(after.tolist(), [1, 1, 0, 1])
        self.assertEqual(removed.tolist(), [True, True, True, False])

    def test_local_cleanup_keeps_previous_band_inclusive_semantics(self):
        after, removed, _ = self.update([[0., 4., 2.7], [.1, 4., -.7], [.2, 4., 2.70001]],
                                        [1]*3, [False]*3, [False]*3, floor=[1., 1., 1.])
        self.assertEqual(removed.tolist(), [True, True, False])


if __name__ == '__main__':
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        unittest.main(verbosity=2)
