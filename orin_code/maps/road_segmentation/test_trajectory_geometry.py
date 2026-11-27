"""Small deterministic trajectory-completion tests; no real-map queries."""
import copy
import unittest

from workspace_runtime import activate
activate()
from resource_guard import ResourceGuard, GuardConfig
GUARD = ResourceGuard(GuardConfig(cpu_threads=1, duty_cycle=.5))
GUARD.wait_if_busy()

import numpy as np
from trajectory_geometry import complete_sections


def section(right=-3., left=3., s=0., road=None, excluded=False):
    u = np.arange(-17.9, 18., .2)
    z = np.zeros_like(u) if road is None else road(u)
    if right is not None:
        z[u < right] += .15
    if left is not None:
        z[u > left] += .15
    return dict(index=int(s), chain_id=0, s=s, center=[s, 0., 2.05],
        forward=[1., 0.], lateral=[0., 1.], profile_u=u, profile_z=z,
        profile_support=np.full(len(u), 30), profile_roughness=np.full(len(u), .01),
        plane=[0., 0., 0.], valid=False, excluded=excluded,
        left_candidates=[], right_candidates=[], confidence=0.)


class CompletionTests(unittest.TestCase):
    def test_flat_traversed_plaza_included_with_explicit_prior(self):
        x = section(None, None, excluded=True)
        out = complete_sections([x])[0]
        self.assertTrue(out['valid']); self.assertFalse(out['excluded'])
        self.assertEqual(out['road_width'], 20.)
        self.assertIn('prior', out['boundary_sources']['left'])

    def test_raised_curbs_block_growth(self):
        out = complete_sections([section(-4.2, 1.8)])[0]
        self.assertAlmostEqual(out['road_right'], -4.2, places=5)
        self.assertAlmostEqual(out['road_left'], 1.8, places=5)

    def test_camber_wide_road_is_not_narrowed(self):
        # Smooth broad crown, near-side trajectory and true16m pavement width.
        road = lambda u: .025*u-.0016*u*u
        out = complete_sections([section(-1.6, 14.4, road=road)])[0]
        self.assertGreater(out['road_width'], 15.7)
        self.assertLessEqual(out['road_width'], 16.3)

    def test_sparse_lower_mode_is_repaired(self):
        x = section(-4.2, 1.8)
        i = np.argmin(abs(x['profile_u']-1.3))
        x['profile_z'][i] = -.3; x['profile_support'][i] = 6
        out = complete_sections([x])[0]
        self.assertTrue(out['profile_repaired'][i])
        self.assertAlmostEqual(out['road_left'], 1.8, places=5)

    def test_car_spike_uses_floor_and_does_not_raise_model(self):
        x = section(-4.2, 1.8)
        i = np.argmin(abs(x['profile_u']+2.3)); x['profile_z'][i] = .7
        out = complete_sections([x])[0]
        self.assertAlmostEqual(out['profile_z'][i], 0., places=5)
        self.assertAlmostEqual(out['road_right'], -4.2, places=5)

    def test_baseline_is_preserved_and_input_unchanged(self):
        x = section(); x.update(valid=True, road_left=2.8, road_right=-2.8,
            confidence=.98, reason='confirmed_bilateral_curbs')
        before = copy.deepcopy(x)
        out = complete_sections([x])[0]
        self.assertEqual(out['road_left'], before['road_left'])
        self.assertEqual(out['confidence'], .98)
        np.testing.assert_array_equal(out['profile_z'], before['profile_z'])
        np.testing.assert_array_equal(x['profile_z'], before['profile_z'])

    def test_cached_null_hole_is_accepted(self):
        x = section(); x['profile_z'] = x['profile_z'].tolist()
        i = int(np.argmin(abs(x['profile_u']-.9))); x['profile_z'][i] = None
        out = complete_sections([x])[0]
        self.assertTrue(out['valid']); self.assertTrue(out['profile_repaired'][i])

    def test_curb_scale_step_never_bridged(self):
        x = section(-3., 3.)
        mask = (x['profile_u'] > 1.) & (x['profile_u'] < 1.4)
        x['profile_z'][mask] = .12
        out = complete_sections([x])[0]
        self.assertLess(out['road_left'], 1.2)

    def test_null_central_plane_remains_unknown(self):
        x = section(); x['plane'] = [None, None, None]
        out = complete_sections([x])[0]
        self.assertFalse(out['valid'])

    def test_long_lateral_hole_not_filled_without_other_floor(self):
        x = section(); mask = (x['profile_u'] > 1.) & (x['profile_u'] < 2.2)
        x['profile_z'][mask] = np.nan
        out = complete_sections([x])[0]
        self.assertLess(out['road_left'], 1.2)

    def test_guard_callback_runs_between_station_batches(self):
        calls = []
        complete_sections([section(s=0.), section(s=1.)],
                          guard_callback=lambda: calls.append(True))
        self.assertGreaterEqual(len(calls), 5)

    def test_two_layer_central_ghost_is_not_a_road_model(self):
        x = section(-3., 3.)
        indices = [int(np.argmin(abs(x['profile_u']-u))) for u in (-.1, .1, .3)]
        x['profile_z'][indices] = .13
        # Both layers have dense support, so sparse-mode cleanup alone cannot
        # reject the raised layer. Three real floor bins remain as valid seeds.
        out = complete_sections([x])[0]
        self.assertTrue(out['valid'])
        self.assertTrue(out['central_outlier_rejected'][indices].all())
        self.assertTrue(np.isnan(out['profile_z'][indices]).all())
        modeled = np.interp(x['profile_u'][indices], out['profile_u'], out['profile_z'])
        self.assertTrue(np.isnan(modeled).all())
        # Caller height classification cannot accept these +13cm ghost points.
        finite = np.isfinite(modeled)
        self.assertFalse(np.any(np.abs(.13-modeled[finite]) <= .08))

    def test_short_outward_spike_is_bounded_by_two_sided_continuity(self):
        records = [section(-4.2, 1.8, s=s) for s in range(-6, 7)]
        records[6] = section(-4.2, 10., s=0.)
        out = complete_sections(records)[6]
        self.assertLessEqual(out['road_left'], 2.7)
        self.assertIn('prior', out['boundary_sources']['left'])
        self.assertAlmostEqual(out['road_right'], -4.2, places=5)

    def test_stable_wide_road_does_not_get_continuity_clipped(self):
        out = complete_sections([section(-1.8, 14.2, s=s) for s in range(-6, 7)])
        for record in out:
            self.assertAlmostEqual(record['road_width'], 16., places=5)
            self.assertNotIn('boundary_prior', record)

    def test_stable_open_plaza_stays_wide(self):
        out = complete_sections([section(None, None, s=s, excluded=True)
                                 for s in range(-6, 7)])
        for record in out:
            self.assertEqual(record['road_width'], 20.)
            self.assertNotIn('boundary_prior', record)

    def test_weak_predictor_jitter_can_use_neighbor_floor_without_crossing_curb(self):
        records = [section(-3.6, 1.8, s=s) for s in range(-4, 5)]
        x = records[4]
        for u, height in [(-.7, -.015), (-.5, .003), (-.3, -.018),
                          (-.1, .025), (.1, .008), (.3, .019), (.5, -.007),
                          (-.9, .022), (-1.1, .027)]:
            x['profile_z'][int(np.argmin(abs(x['profile_u']-u)))] = height
        out = complete_sections(records)[4]
        self.assertLessEqual(out['road_right'], -3.4)
        self.assertGreaterEqual(out['road_right'], -3.7)

    def test_six_centimetre_measured_step_wins_over_wider_neighbors(self):
        records = [section(-4.2, 4., s=s) for s in range(-4, 5)]
        x = section(-4.2, None, s=0.)
        x['profile_z'][x['profile_u'] > 1.8] = .06
        records[4] = x
        out = complete_sections(records)[4]
        self.assertAlmostEqual(out['road_left'], 1.8, places=5)
        self.assertEqual(out['boundary_sources']['left'], 'raised_step')


if __name__ == '__main__':
    try:
        unittest.main()
    finally:
        GUARD.close()
