#!/usr/bin/env python3
"""Geometric safety witnesses for isolated red-point deletion.

These fixtures describe scenes independently of how the deletion classifier
implements its gates. Full-map blue/history protection and PCD subsequence
checks belong to the export caller, which alone sees labels and source indices.
"""
from workspace_runtime import activate
ROOT = activate()
import unittest
from resource_guard import ResourceGuard


def road_samples(slope=(0., 0.), center=(0., 0., 0.)):
    """An irregularly oriented pair of complete scan rings on paving."""
    import numpy as np
    angle = np.arange(24) * (2 * np.pi / 24) + .031
    xy = np.concatenate([np.column_stack((r*np.cos(angle), r*np.sin(angle)))
                         for r in (.38, .68)])
    z = xy @ np.asarray(slope)
    return np.column_stack((xy, z)) + np.asarray(center)


class IsolatedRedDeletionTests(unittest.TestCase):
    def evaluate(self, point=(0., 0., .025), blue=None, red=()):
        from road_noise_filter import evaluate_candidate
        return evaluate_candidate(point, road_samples() if blue is None else blue, red)

    def test_isolated_near_pavement_return_is_removed(self):
        remove, _, diagnostics = self.evaluate()
        self.assertTrue(remove)
        self.assertAlmostEqual(diagnostics['height_residual_m'], .025)

    def test_crossfall_and_map_translation_do_not_prevent_cleanup(self):
        import numpy as np
        center = np.array([-137., 146., 1.7])
        blue = road_samples(slope=(.10, -.04), center=center)
        self.assertTrue(self.evaluate(center + [0., 0., -.035], blue=blue)[0])

    def test_road_edge_has_only_one_sided_support(self):
        blue = road_samples()
        blue = blue[blue[:, 1] >= 0]
        self.assertGreaterEqual(len(blue), 12)
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_gap_side_does_not_count_as_road_interior(self):
        import numpy as np
        blue = road_samples()
        angle = np.mod(np.arctan2(blue[:, 1], blue[:, 0]), 2*np.pi)
        blue = blue[angle > np.radians(145)]
        self.assertGreaterEqual(len(blue), 12)
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_sparse_road_support_cannot_authorize_deletion(self):
        self.assertFalse(self.evaluate(blue=road_samples()[::5])[0])

    def test_distant_blue_road_is_not_local_support(self):
        blue = road_samples()
        blue[:, :2] *= 4
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_scan_line_does_not_define_a_road_patch(self):
        import numpy as np
        x = np.linspace(-.7, .7, 40)
        blue = np.column_stack((x, x*.001, x*0))
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_low_obstacle_and_below_surface_return_are_kept(self):
        for height in (.15, -.15):
            with self.subTest(height=height):
                self.assertFalse(self.evaluate(point=(0., 0., height))[0])

    def test_small_red_obstacle_cluster_is_kept(self):
        red = [[.08, .02, .025], [-.07, -.03, .04], [.04, -.08, .06]]
        self.assertFalse(self.evaluate(red=red)[0])

    def test_close_red_pair_is_not_a_single_isolated_return(self):
        # A two-return low object must not lose its bottom return merely
        # because it has no tall vertical continuation.
        self.assertFalse(self.evaluate(red=[[.045, .03, .08]])[0])

    def test_sparse_pole_base_with_upper_returns_is_kept(self):
        # The pole has no second return within the short isolation radius.
        red = [[.035, -.04, .55], [.02, .03, .86]]
        self.assertFalse(self.evaluate(red=red)[0])

    def test_unrelated_distant_objects_do_not_block_true_isolated_noise(self):
        red = [[1.8, 0., .025], [1., 1., 2.], [-1.2, -.4, -.3]]
        self.assertTrue(self.evaluate(red=red)[0])

    def test_two_blue_height_layers_are_ambiguous(self):
        blue = road_samples()
        blue[::2, 2] += .18
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_rough_blue_surface_is_not_confirmed_paving(self):
        import numpy as np
        blue = road_samples()
        blue[:, 2] += .065*np.sin(np.arange(len(blue))*2.3)
        self.assertFalse(self.evaluate(blue=blue)[0])

    def test_steep_blue_patch_is_kept_conservatively(self):
        self.assertFalse(self.evaluate(blue=road_samples(slope=(.55, .05)))[0])

    def test_neighbor_order_and_input_records_are_preserved(self):
        import numpy as np
        point = np.array([0., 0., .025])
        blue = road_samples()
        red = np.array([[1.8, 0., .025], [1., 1., 2.]])
        originals = [a.copy() for a in (point, blue, red)]
        result = self.evaluate(point, blue, red)
        permuted = self.evaluate(point, blue[::-1], red[::-1])
        self.assertEqual(result[:2], permuted[:2])
        self.assertTrue(result[0])
        for actual, expected in zip((point, blue, red), originals):
            np.testing.assert_array_equal(actual, expected)

    def test_nonfinite_or_missing_evidence_never_deletes(self):
        import numpy as np
        self.assertFalse(self.evaluate(point=(0., 0., np.nan))[0])
        self.assertFalse(self.evaluate(blue=[])[0])
        blue = road_samples(); blue[3, 2] = np.inf
        self.assertFalse(self.evaluate(blue=blue)[0])
        self.assertFalse(self.evaluate(red=[[0., np.nan, 1.]])[0])


if __name__ == '__main__':
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        unittest.main(verbosity=2)
