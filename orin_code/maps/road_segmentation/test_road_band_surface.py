#!/usr/bin/env python3
"""Independent geometric cases for removing all red in a road-height band."""
from workspace_runtime import activate
ROOT = activate()
import unittest
from resource_guard import ResourceGuard


def paved_grid(x=(-2., 2.), y=(-2., 2.), spacing=.25, slope=(.0, .0), z0=0.):
    import numpy as np
    xx, yy = np.meshgrid(np.arange(x[0], x[1]+spacing/4, spacing),
                         np.arange(y[0], y[1]+spacing/4, spacing))
    xy = np.column_stack((xx.ravel(), yy.ravel()))
    return np.column_stack((xy, z0+xy @ np.asarray(slope)))


class RoadBandSurfaceTests(unittest.TestCase):
    def surface(self, points=None):
        from road_band_surface import RoadBandSurface
        return RoadBandSurface(paved_grid() if points is None else points)

    def test_local_height_follows_sloped_road(self):
        import numpy as np
        slope = np.array([.18, -.07])
        surface = self.surface(paved_grid(slope=slope, z0=2.3))
        xy = np.array([[-1.71, .66], [.135, -.27], [1.61, 1.33]])
        floor, support = surface.query(xy)
        self.assertTrue(support.all())
        np.testing.assert_allclose(floor, 2.3+xy @ slope, atol=1.e-12)

    def test_height_band_is_inclusive_and_rejects_outside(self):
        import numpy as np
        from road_band_surface import select_red_band
        floor = np.full(6, 1.)
        heights = floor+np.array([-1.7, 1.7, -1.70001, 1.70001, 0., .6])
        points = np.column_stack((np.zeros((6, 2)), heights))
        take = select_red_band(points, np.ones(6), floor, np.ones(6, bool))
        self.assertEqual(take.tolist(), [True, True, False, False, True, True])

    def test_vertical_band_uses_road_height_not_global_z(self):
        import numpy as np
        from road_band_surface import select_red_band
        blue = paved_grid(slope=(.2, .1), z0=-3.)
        surface = self.surface(blue)
        xy = np.array([[1., 1.], [-1., 0.], [0., 0.]])
        floor, supported = surface.query(xy)
        points = np.column_stack((xy, floor+[-1.6, 1.6, 1.8]))
        take = select_red_band(points, np.ones(3), floor, supported)
        self.assertEqual(take.tolist(), [True, True, False])

    def test_red_cluster_and_pole_returns_are_now_all_removed(self):
        import numpy as np
        from road_band_surface import select_red_band
        heights = np.array([0., .2, .4, .7, 1., 1.5, 1.69])
        points = np.column_stack((np.full(len(heights), .13),
                                  np.full(len(heights), -.17), heights))
        floor, supported = self.surface().query(points[:, :2])
        take = select_red_band(points, np.ones(len(points)), floor, supported)
        self.assertTrue(take.all())

    def test_blue_is_preserved_at_every_height(self):
        import numpy as np
        from road_band_surface import select_red_band
        points = np.array([[0., 0., -1.], [0., 0., 0.], [0., 0., 1.], [0., 0., 3.]])
        take = select_red_band(points, np.full(4, 2), np.zeros(4), np.ones(4, bool))
        self.assertFalse(take.any())

    def test_nearby_but_outside_blue_hull_is_not_expanded(self):
        import numpy as np
        xy = np.array([[2.01, 0.], [-2.01, 0.], [0., 2.01], [0., -2.01]])
        floor, supported = self.surface().query(xy)
        self.assertFalse(supported.any())
        self.assertTrue(np.isnan(floor).all())

    def test_separate_roads_do_not_join_across_wide_gap(self):
        import numpy as np
        blue = np.concatenate((paved_grid(x=(-3., -1.25)), paved_grid(x=(1.25, 3.))))
        floor, supported = self.surface(blue).query([[0., 0.], [0., .8], [-2., .1], [2., .1]])
        self.assertEqual(supported.tolist(), [False, False, True, True])

    def test_small_interior_sampling_gap_can_be_interpolated(self):
        import numpy as np
        blue = paved_grid()
        blue = blue[np.linalg.norm(blue[:, :2], axis=1) > .4]
        floor, supported = self.surface(blue).query([[0., 0.], [.1, -.1]])
        self.assertTrue(supported.all())
        np.testing.assert_allclose(floor, 0.)

    def test_large_unobserved_hole_is_not_filled(self):
        import numpy as np
        blue = paved_grid(x=(-4., 4.), y=(-4., 4.))
        blue = blue[np.max(np.abs(blue[:, :2]), axis=1) >= 2.]
        floor, supported = self.surface(blue).query([[0., 0.], [.3, -.2]])
        self.assertFalse(supported.any())
        self.assertTrue(np.isnan(floor).all())

    def test_almost_collinear_samples_do_not_make_wide_road(self):
        blue = [[-.5, 0., 0.], [0., 1.e-7, 0.], [.5, 0., 0.]]
        _, supported = self.surface(blue).query([[0., .5e-7], [.01, .1]])
        self.assertFalse(supported.any())

    def test_same_cell_height_layers_remain_a_hole(self):
        import numpy as np
        blue = paved_grid(x=(-1., 1.), y=(-1., 1.), spacing=.5)
        # Four additional low roof/deck returns share road XY cells. They
        # must not vanish and let triangulation silently cross the ambiguity.
        extra = np.array([[0., 0., 1.], [.5, 0., 1.], [0., .5, 1.], [.5, .5, 1.]])
        surface = self.surface(np.concatenate((blue, extra)))
        _, supported = surface.query([[.2, .2], [.1, .3]])
        self.assertFalse(supported.any())
        self.assertEqual(surface.statistics['ambiguous_height_cells'], 4)

    def test_a_vertical_step_cannot_be_interpolated_as_road(self):
        blue = paved_grid(x=(-1., 1.), y=(-1., 1.), spacing=.25)
        blue[blue[:, 0] > 0., 2] += 2.
        _, supported = self.surface(blue).query([[.1, .15]])
        self.assertFalse(supported.any())

    def test_query_batch_partition_and_source_permutation(self):
        import numpy as np
        blue = paved_grid(slope=(.03, .12), z0=.4)
        xy = np.array([[.14, .13], [-1.3, .14], [2.01, 0.], [.6, -.72]])
        surface = self.surface(blue)
        whole_z, whole_s = surface.query(xy)
        chunks = [surface.query(xy[:1]), surface.query(xy[1:3]), surface.query(xy[3:])]
        np.testing.assert_allclose(whole_z, np.concatenate([x[0] for x in chunks]), equal_nan=True)
        np.testing.assert_array_equal(whole_s, np.concatenate([x[1] for x in chunks]))
        reverse_z, reverse_s = self.surface(blue[::-1]).query(xy)
        np.testing.assert_allclose(whole_z, reverse_z, equal_nan=True)
        np.testing.assert_array_equal(whole_s, reverse_s)

    def test_aggregated_vertices_are_actual_blue_returns(self):
        import numpy as np
        blue = np.array([[0., 0., 0.], [.04, .03, .02], [.08, .07, .01],
                         [.5, 0., 0.], [0., .5, 0.], [.5, .5, 0.]])
        surface = self.surface(blue)
        for vertex in surface.vertices:
            self.assertTrue(np.any(np.all(blue == vertex, axis=1)))

    def test_missing_and_nonfinite_evidence_do_not_delete(self):
        import numpy as np
        from road_band_surface import select_red_band
        floor, supported = self.surface(np.empty((0, 3))).query([[0., 0.], [1., 1.]])
        self.assertFalse(supported.any())
        self.assertFalse(select_red_band(np.zeros((2, 3)), [0, 1], floor, supported).any())
        floor, supported = self.surface().query([[np.nan, 0.], [0., np.inf]])
        self.assertFalse(supported.any())
        with self.assertRaises(ValueError):
            self.surface([[0., 0., np.inf]])

    def test_xy_exclusion_overrides_height_band_for_all_red_labels(self):
        import numpy as np
        from road_band_surface import select_red_band
        points = np.array([[0., 0., .8], [0., 0., .8], [0., 0., .8]])
        take = select_red_band(points, [0, 1, 1], np.zeros(3), np.ones(3, bool), [True, True, False])
        self.assertEqual(take.tolist(), [False, False, True])


class ExistingBoundaryWitnesses(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from road_band_surface import ReviewedRoadBoundaries
        cls.boundaries = ReviewedRoadBoundaries(ROOT)

    def test_low_lawn_and_real_paved_branch_have_different_footprints(self):
        actual = self.boundaries.excluded([[-25., 8.], [-25., 0.], [-10., 10.]])
        self.assertEqual(actual.tolist(), [True, False, False])

    def test_measured_curved_island_and_main_road_are_separated(self):
        actual = self.boundaries.excluded([[-150.6, -114.], [-149.8, -114.], [-149., -122.]])
        self.assertEqual(actual.tolist(), [True, False, False])

    def test_entry_curb_inside_band_remains_excluded(self):
        # Green right entry edge passes through (-132.2,146.5). The first
        # witness lies 0.10m on its road side, within the accepted curb band.
        actual = self.boundaries.excluded([[-132.293, 146.537], [-133., 146.5], [-131.9, 146.5]])
        self.assertEqual(actual.tolist(), [True, False, True])

    def test_east_access_island_does_not_erase_main_or_branch_road(self):
        actual = self.boundaries.excluded([[-60., 134.], [-62., 145.], [-52., 132.]])
        self.assertEqual(actual.tolist(), [True, False, False])

    def test_entry_open_end_and_unreviewed_area_are_not_fake_curbs(self):
        actual = self.boundaries.excluded([[-136., 143.8], [1000., 1000.]])
        self.assertEqual(actual.tolist(), [False, False])


if __name__ == '__main__':
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        unittest.main(verbosity=2)
