"""Small numerical regressions for continuous road-surface interpolation."""
import math
import time
import unittest

from workspace_runtime import activate
activate()
from resource_guard import ResourceGuard
guard = ResourceGuard({'cpu_threads': 1})
guard.wait_if_busy()

import numpy as np
from continuous_surface_mesh import build_surface_mesh, TriangleSurfaceIndex


def section(index, center, forward=(1., 0.), bounds=(-3., 3.),
            z_function=None, chain_id=0, valid=True):
    center = np.asarray(center, dtype=float)
    forward = np.asarray(forward, dtype=float)
    lateral = np.array([-forward[1], forward[0]])
    u = np.linspace(bounds[0], bounds[1], 61)
    xy = center[:2] + u[:, None]*lateral
    z = np.zeros(len(u)) if z_function is None else z_function(xy)
    return {'index': index, 's': float(index), 'chain_id': chain_id,
            'center': np.r_[center[:2], 3.], 'forward': forward, 'lateral': lateral,
            'road_right': bounds[0], 'road_left': bounds[1],
            'profile_u': u, 'profile_z': z, 'plane': [0., 0., 0.],
            'valid': valid, 'confidence': .8}


class ContinuousSurfaceTests(unittest.TestCase):
    def setUp(self):
        guard.wait_if_busy()
        self.began = time.monotonic()

    def tearDown(self):
        guard.checkpoint(time.monotonic()-self.began)

    def test_turn_gap_between_independent_strips_is_covered(self):
        records = []
        for i, angle in enumerate((0., .1)):
            center = (10.*math.sin(angle), 10.*(1.-math.cos(angle)))
            records.append(section(i, center, (math.cos(angle), math.sin(angle)), (-6., 6.)))
        # At the outside of a turn the independent +/- .65 m strips separate.
        endpoints = [r['center'][:2] - 5.5*r['lateral'] for r in records]
        xy = np.mean(endpoints, axis=0)
        longitudinal = [np.dot(xy-r['center'][:2], r['forward']) for r in records]
        self.assertTrue(all(abs(s) > .65 for s in longitudinal))
        triangles, metadata = build_surface_mesh(records)
        query = TriangleSurfaceIndex(triangles).query(xy[None, :])
        self.assertTrue(query['support'][0])
        self.assertAlmostEqual(query['z'][0], 0., places=12)
        self.assertEqual(metadata['station_pairs_accepted'], 1)
        # A high curb/object is still rejected by the caller's 8 cm Z gate.
        self.assertFalse(abs(.18-query['z'][0]) <= .08)

    def test_exact_plane_interpolation_and_no_boundary_extrapolation(self):
        plane = lambda xy: 2. + .07*xy[:, 0] - .03*xy[:, 1]
        records = [section(i, (i, 2.), z_function=plane) for i in (0, 1)]
        triangles, _ = build_surface_mesh(records)
        xy = np.array([[.23, .1], [.91, 4.5], [0., 2.], [1.01, 2.], [.5, 5.]])
        query = TriangleSurfaceIndex(triangles).query(xy)
        np.testing.assert_array_equal(query['support'], [True, True, True, False, False])
        np.testing.assert_allclose(query['z'][:3], plane(xy[:3]), atol=1.e-12)

    def test_narrow_unknown_profile_gap_is_not_bridged(self):
        records = [section(i, (i, 0.), bounds=(-1., 1.)) for i in (0, 1)]
        for record in records:
            record['profile_u'] = [-1., -.03, 0., .03, 1.]
            record['profile_z'] = [0., 0., np.nan, 0., 0.]
        triangles, metadata = build_surface_mesh(records, lateral_spacing=.4, boundary_inset=0.)
        query = TriangleSurfaceIndex(triangles).query(np.array([[.5, .05], [.5, .5]]))
        np.testing.assert_array_equal(query['support'], [False, True])
        self.assertGreater(metadata['rejections']['unknown_profile_interval'], 0)

    def test_invalid_stations_gaps_and_branches_never_join(self):
        records = [section(0, (0., 0.)), section(1, (1., 0.), valid=False), section(2, (2., 0.))]
        triangles, _ = build_surface_mesh(records)
        self.assertEqual(len(triangles), 0)
        triangles, _ = build_surface_mesh([section(0, (0., 0.)), section(2, (2., 0.))])
        self.assertEqual(len(triangles), 0)
        triangles, _ = build_surface_mesh([section(0, (0., 0.)), section(1, (1., 0.), chain_id=1)])
        self.assertEqual(len(triangles), 0)
        branch = section(1, (1., 0.))
        branch.update(branch=True, branch_id=17)
        triangles, _ = build_surface_mesh([section(0, (0., 0.)), branch])
        self.assertEqual(len(triangles), 0)

    def test_overlapping_conflicting_layers_are_unknown(self):
        triangle = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
        upper = triangle + [0., 0., .20]
        index = TriangleSurfaceIndex(np.array([triangle, upper]))
        result = index.query(np.array([[.2, .2], [2., 2.], [np.nan, 0.]]))
        np.testing.assert_array_equal(result['conflict'], [True, False, False])
        self.assertFalse(result['support'].any())
        self.assertTrue(np.isnan(result['z']).all())
        self.assertEqual(result['triangle_count'][0], 2)
        duplicate = TriangleSurfaceIndex(np.array([triangle, triangle]))
        result = duplicate.query(np.array([[.2, .2]]))
        self.assertTrue(result['support'][0])
        self.assertFalse(result['conflict'][0])

    def test_degenerate_or_folded_triangles_are_rejected(self):
        degenerate = np.array([[[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]]])
        index = TriangleSurfaceIndex(degenerate)
        self.assertEqual(index.discarded_triangles, 1)
        self.assertFalse(index.query(np.array([[1., 0.]]))['support'][0])
        records = []
        for i, angle in enumerate((0., .2)):
            record = section(i, (math.sin(angle), 1.-math.cos(angle)),
                             (math.cos(angle), math.sin(angle)), (-3., 3.))
            record['s'] = i*.2
            records.append(record)
        _, metadata = build_surface_mesh(records)
        self.assertGreater(metadata['rejections'].get('fold_or_degenerate', 0), 0)

    def test_steep_cross_station_jump_is_not_a_road_surface(self):
        records = [section(0, (0., 0.)), section(1, (1., 0.))]
        records[1]['profile_z'] += .7
        triangles, metadata = build_surface_mesh(records)
        self.assertEqual(len(triangles), 0)
        self.assertGreater(metadata['rejections']['surface_slope'], 0)


if __name__ == '__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        guard.close()
