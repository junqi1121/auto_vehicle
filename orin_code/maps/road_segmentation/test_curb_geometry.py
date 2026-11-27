"""Reproducible, small synthetic curb tests; run python3 -B test_curb_geometry.py.

No map, bag, network, model or GPU is used. Runtime setup and resource guards
precede NumPy imports; any runtime directories stay inside this workspace.
"""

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

from curb_geometry import (CurbConfig, _side_candidates, _surface_height, analyze_section,
                           refine_section_sequence)


def scene(width=6., center=(0., 0., 2.05), heading=0., slope=0., cross=0.,
          vehicle=False, bounds=None):
    forward = np.array([np.cos(heading), np.sin(heading)])
    lateral = np.array([-forward[1], forward[0]])
    center = np.asarray(center)
    right, left = (-width / 2., width / 2.) if bounds is None else bounds
    longitudinal = np.arange(-1.4, 1.401, .2)
    transverse = np.arange(min(-8.05, right - 2.05), max(8.051, left + 2.051), .1)
    surface, corner = [], []
    for s in longitudinal:
        for u in transverse:
            step = .15 if u < right or u > left else 0.
            if vehicle and u > left + .4:
                step = 1.3
            xy = center[:2] + s * forward + u * lateral
            surface.append([xy[0], xy[1], center[2] - 2.05 + slope*s + cross*u + step])
        for u in (right, left):
            xy = center[:2] + s * forward + u * lateral
            corner.append([xy[0], xy[1], center[2] - 2.05 + slope*s + cross*u + .15])
    return np.asarray(surface), np.asarray(corner), center, forward


class CurbGeometryTests(unittest.TestCase):
    def setUp(self):
        GUARD.wait_if_busy()
        self.started = time.monotonic()
        self.config = CurbConfig()

    def tearDown(self):
        GUARD.checkpoint(time.monotonic() - self.started)

    def analyze(self, **kwargs):
        surface, corner, center, forward = scene(**kwargs)
        return analyze_section(surface, corner, center, forward, self.config)

    def records(self, gap=()):
        base = self.analyze()
        self.assertTrue(base["valid"])
        records = []
        for i in range(18):
            record = dict(base, center=np.array([float(i), 0., 2.05]),
                          index=i, pose_index=100+i, s=float(i), chain_id="main")
            if i in gap:
                record = dict(record, geometric_valid=False, valid=False,
                              pair_candidates=[], left_candidates=[], left_valid=False,
                              reason="missing_curb")
            records.append(record)
        return records

    def test_supported_six_meter_road_and_input_immutability(self):
        surface, corner, center, forward = scene()
        original_surface, original_corner = surface.copy(), corner.copy()
        result = analyze_section(surface, corner, center, forward, self.config)
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["road_right"], -3., delta=.21)
        self.assertAlmostEqual(result["road_left"], 3., delta=.21)
        self.assertFalse(result["sequence_supported"])
        np.testing.assert_array_equal(surface, original_surface)
        np.testing.assert_array_equal(corner, original_corner)

    def test_wide_asymmetric_road_is_not_cropped_to_trajectory_corridor(self):
        result = self.analyze(bounds=(-1.8, 14.6), cross=-.015)
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["road_width"], 16.4, delta=.25)

    def test_rotated_local_frame_recovers_longitudinal_and_cross_slopes(self):
        result = self.analyze(center=(10., 20., 7.05), heading=.6,
                              slope=.03, cross=.02)
        self.assertTrue(result["valid"])
        np.testing.assert_allclose(result["plane"], [.03, .02, 5.], atol=1e-9)
        self.assertAlmostEqual(float(np.linalg.norm(result["ground_normal"])), 1.)

    def test_flat_plaza_single_curb_and_missing_corner_are_unknown(self):
        surface, corner, center, forward = scene()
        one = analyze_section(surface, corner[corner[:, 1] < 0], center, forward, self.config)
        self.assertFalse(one["valid"])
        self.assertTrue(one["right_valid"])
        self.assertFalse(one["left_valid"])
        none = analyze_section(surface, np.empty((0, 3)), center, forward, self.config)
        self.assertFalse(none["valid"])
        surface[:, 2] = 0.
        plaza = analyze_section(surface, np.empty((0, 3)), center, forward, self.config)
        self.assertFalse(plaza["valid"])

    def test_narrow_ditch_and_short_vehicle_platform_are_not_road(self):
        self.assertFalse(self.analyze(width=1.6)["valid"])
        self.assertFalse(self.analyze(vehicle=True)["valid"])

    def platform_candidates(self, width, side, missing_nearest=False):
        # An explicit profile isolates the fitted-platform contract from
        # profile-layer estimation. Corner evidence is unchanged between cases.
        u = np.arange(-17.9, 18., self.config.lateral_bin)
        outward = side*u - 3.
        z = np.zeros(len(u))
        z[outward > 0.] = .15
        z[outward > width + 1e-7] = .8
        support = np.full(len(u), 20, dtype=np.int32)
        if missing_nearest:
            nearest = np.argmin(np.abs(outward - .1))
            z[nearest] = np.nan
            support[nearest] = 0
        record = {'profile_u': u, 'profile_z': z, 'profile_support': support,
                  'profile_roughness': np.zeros(len(u)), 'plane': np.zeros(3),
                  'center': np.array([0., 0., 2.05]), 'lateral': np.array([0., 1.])}
        # The edge points are within the existing 0.3 m tolerance. Their
        # location keeps this fixture's edge unambiguous at the 0.2 m bin scale.
        corners = np.array([[-.8, side*2.8, .15], [0., side*2.8, .15], [.8, side*2.8, .15]])
        return _side_candidates(record, corners, side, self.config)

    def test_adjacent_six_decimeter_platform_survives_far_contamination(self):
        for side in (-1, 1):
            candidates = self.platform_candidates(.6, side)
            self.assertEqual(len(candidates), 1)
            self.assertAlmostEqual(candidates[0]['u'], side*3., places=6)
            self.assertAlmostEqual(candidates[0]['platform_width'], .6, places=6)
            self.assertAlmostEqual(candidates[0]['step_height'], .15, places=6)

    def test_four_decimeter_platform_before_contamination_is_rejected(self):
        for side in (-1, 1):
            self.assertEqual(self.platform_candidates(.4, side), [])

    def test_missing_nearest_outer_bin_cannot_skip_to_far_platform(self):
        for side in (-1, 1):
            self.assertEqual(self.platform_candidates(1.2, side, missing_nearest=True), [])

    def test_platform_uses_longest_valid_contiguous_prefix(self):
        for side in (-1, 1):
            candidates = self.platform_candidates(.8, side)
            self.assertEqual(len(candidates), 1)
            self.assertAlmostEqual(candidates[0]['platform_width'], .8, places=6)

    def test_longitudinal_confirmation_requires_independent_spatial_support(self):
        records = self.records()
        short = refine_section_sequence(records[:4], self.config)
        self.assertFalse(any(record["valid"] for record in short))
        confirmed = refine_section_sequence(records, self.config)
        self.assertTrue(all(record["valid"] for record in confirmed))
        self.assertGreaterEqual(confirmed[0]["independent_support_windows"], 2)
        self.assertEqual(confirmed[3]["pose_index"], 103)
        self.assertFalse(records[0]["sequence_supported"])

    def test_three_meter_gap_is_allowed_but_four_meter_gap_is_not(self):
        records = self.records({6, 7, 8})
        result = refine_section_sequence(records, self.config)
        for i in (6, 7, 8):
            self.assertTrue(result[i]["valid"])
            self.assertTrue(result[i]["interpolated"])
            self.assertFalse(result[i]["observed"])
            self.assertFalse(result[i]["left_valid"])
            self.assertEqual(result[i]["pose_index"], 100+i)
        result = refine_section_sequence(self.records({6, 7, 8, 9}), self.config)
        self.assertFalse(any(result[i]["valid"] for i in (6, 7, 8, 9)))

    def test_exclusion_or_new_interior_curb_prevents_gap_bridge(self):
        records = self.records({7})
        records[7]["excluded"] = True
        self.assertFalse(refine_section_sequence(records, self.config)[7]["valid"])
        records = self.records({7})
        records[7]["left_candidates"] = [dict(records[6]["left_candidates"][0], u=2.)]
        self.assertFalse(refine_section_sequence(records, self.config)[7]["valid"])

    def test_narrow_raised_island_cannot_hide_in_gap_quantile(self):
        records = self.records({7})
        profile = records[7]["profile_z"].copy()
        island = (records[7]["profile_u"] > 1.) & (records[7]["profile_u"] < 1.7)
        profile[island] += .15
        records[7]["profile_z"] = profile
        self.assertFalse(refine_section_sequence(records, self.config)[7]["valid"])

    def test_height_interpolation_does_not_cross_missing_profile_bins(self):
        record = self.analyze()
        record["profile_z"] = record["profile_z"].copy()
        nearest = np.argmin(np.abs(record["profile_u"] - .1))
        record["profile_z"][nearest] = np.nan
        self.assertTrue(np.isnan(_surface_height(record, [0., 0.])))


if __name__ == "__main__":
    try:
        result = unittest.main(verbosity=2, exit=False)
    finally:
        GUARD.close()
    sys.exit(0 if result.result.wasSuccessful() else 1)
