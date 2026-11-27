"""Measured-grid regressions, using small independent synthetic surfaces."""
import time
import unittest

from workspace_runtime import activate
activate()
from resource_guard import ResourceGuard
guard = ResourceGuard({'cpu_threads': 1})
guard.wait_if_busy()

import numpy as np
from continuous_surface_mesh import TriangleSurfaceIndex
from geometry_pipeline import inside_polygons
from map_surface_grid import build_measured_grid


class SmallBatchGuard:
    """Tests have an outer resource check/duty checkpoint per small fixture."""
    def checkpoint(self, _elapsed):
        guard.check_stop()


def fixture(surface=None, spacing=.25):
    x, y = np.meshgrid(np.arange(-5., 5.+.01, spacing),
                       np.arange(-3.75, 3.75+.01, spacing))
    xy = np.column_stack((x.ravel(), y.ravel()))
    z = np.zeros(len(xy)) if surface is None else surface(xy)
    points = np.column_stack((xy, z, np.zeros(len(xy))))
    return points


def config():
    return {'road_polygon_xy': [[-5.1, -3.85], [5.1, -3.85],
                                [5.1, 3.85], [-5.1, 3.85]],
            'surface_search_z_range': [-.5, 1.],
            'sample_cell_m': .25, 'grid_step_m': .5,
            'node_radius_m': 1., 'max_surface_slope': .25,
            'prior_search_tolerance_m': .18, 'max_roughness_m': .035}


def build(points, settings=None, is_corner=None):
    if is_corner is None:
        is_corner = np.zeros(len(points), dtype=bool)
    triangles, details, report = build_measured_grid(
        points, is_corner, config() if settings is None else settings, SmallBatchGuard())
    return TriangleSurfaceIndex(triangles), details, report


class MeasuredSurfaceGridTests(unittest.TestCase):
    def setUp(self):
        guard.wait_if_busy()
        self.began = time.monotonic()

    def tearDown(self):
        guard.checkpoint(time.monotonic()-self.began)

    def test_road_slope_camber_and_piecewise_grade_retain_heights(self):
        # The |x| term introduces a grade change; y^2 represents road camber.
        surface = lambda xy: .012*xy[:, 0] + .004*xy[:, 1]**2 + .002*np.abs(xy[:, 0])
        index, details, _ = build(fixture(surface))
        x, y = np.meshgrid(np.arange(-4.4, 4.41, .2), np.arange(-3.1, 3.11, .2))
        xy = np.column_stack((x.ravel(), y.ravel()))
        result = index.query(xy)
        self.assertTrue(result['support'].all())
        self.assertLess(np.max(np.abs(result['z']-surface(xy))), .015)
        self.assertGreater(np.ptp(result['z']), .10)
        self.assertTrue(np.isfinite(details['slopes'][np.isfinite(details['z'])]).all())

    def test_dense_elevated_objects_do_not_create_raised_floor(self):
        points = fixture()
        patch = (np.abs(points[:, 0]) <= .75) & (np.abs(points[:, 1]) <= .75)
        # An opaque raised object supplies only its top, many times denser
        # than surrounding ground. Spatial balancing and the prior must
        # prevent this density from turning the top into a road surface.
        object_points = np.repeat(points[patch], 15, axis=0)
        object_points[:, 2] = .45
        points = np.concatenate((points[~patch], object_points))
        self.assertLess(len(points), 20000)
        index, details, _ = build(points)
        result = index.query(np.array([[0., 0.], [.7, .7], [2., 1.]]))
        self.assertTrue(result['support'][-1])
        self.assertTrue(np.all(np.abs(result['z'][result['support']]) < .03))
        self.assertTrue(np.all(details['samples'][:, 2] < .1))
        # Whether the center is unobserved or interpolated from nearby floor,
        # the object samples cannot pass the caller's 8 cm height gate.
        predicted = index.query(object_points[:, :2])
        accepted = np.zeros(len(object_points), dtype=bool)
        observed = predicted['support']
        accepted[observed] = np.abs(object_points[observed, 2]-predicted['z'][observed]) <= .08
        self.assertFalse(accepted.any())

    def test_supported_floor_has_no_angular_or_radial_gaps(self):
        # Query radial spokes and staggered angular samples across a fully
        # measured road, independent of any trajectory station orientation.
        index, _, _ = build(fixture())
        angles = np.arange(0., 2.*np.pi, .017)
        radii = np.linspace(.05, 3., 51)
        radius, angle = np.meshgrid(radii, angles)
        xy = np.column_stack(((radius*np.cos(angle)).ravel(),
                              (radius*np.sin(angle)).ravel()))
        result = index.query(xy)
        self.assertTrue(result['support'].all())
        np.testing.assert_allclose(result['z'], 0., atol=1.e-12)

    def test_large_raw_support_gap_remains_unknown(self):
        points = fixture()
        points = points[np.abs(points[:, 0]) >= 1.8]
        index, _, _ = build(points)
        x, y = np.meshgrid(np.linspace(-.4, .4, 9), np.linspace(-2., 2., 9))
        empty = np.column_stack((x.ravel(), y.ravel()))
        self.assertFalse(index.query(empty)['support'].any())
        self.assertTrue(index.query(np.array([[-3., 0.], [3., 0.]]))['support'].all())

    def test_training_uses_only_surf_inside_footprint_and_caller_clips_output(self):
        points = fixture()
        settings = config()
        settings['road_polygon_xy'] = [[-3., -2.], [3., -2.], [3., 2.], [-3., 2.]]
        outside = ~inside_polygons(points[:, :2], [settings['road_polygon_xy']])
        points[outside, 2] = .55
        # Extra CornerMap points inside the road must not train the floor.
        corners = fixture(spacing=.5)
        corners[:, 2] = .6
        is_corner = np.r_[np.zeros(len(points), dtype=bool), np.ones(len(corners), dtype=bool)]
        index, details, _ = build(np.concatenate((points, corners)), settings, is_corner)
        self.assertTrue(inside_polygons(details['samples'][:, :2], [settings['road_polygon_xy']]).all())
        np.testing.assert_allclose(details['samples'][:, 2], 0., atol=1.e-12)
        query_xy = np.array([[0., 0.], [3.2, 0.], [0., 2.2]])
        predicted = index.query(query_xy)
        accepted = predicted['support'] & inside_polygons(query_xy, [settings['road_polygon_xy']])
        np.testing.assert_array_equal(accepted, [True, False, False])


if __name__ == '__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        guard.close()
