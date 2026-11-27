"""Small synthetic checks for measured-profile recovery; no map or model I/O."""
from workspace_runtime import activate
activate()
from resource_guard import ResourceGuard

import unittest
import time


class RepairTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        global np, repair_profile
        cls.guard = ResourceGuard()
        cls.guard.wait_if_busy()
        cls.started = time.monotonic()
        import numpy as np
        from trajectory_profile_repair import repair_profile

    @classmethod
    def tearDownClass(cls):
        try:
            cls.guard.checkpoint(time.monotonic()-cls.started)
        finally:
            cls.guard.close()

    def record(self):
        return {'center': [0., 0., 2.059], 'forward': [1., 0.], 'index': 82,
                'chain_id': 0, 's': 82., 'reason': 'old_bad_plane',
                'plane': [0., 0., -.18], 'profile_z': [1., 2.],
                'valid': False, 'road_left': 5., 'left_candidates': [{'u': 5.}]}

    def surface(self, missing=None, curb=14.4):
        points = []
        for u in np.arange(-17.9, 18., .2):
            if missing is not None and abs(u-missing) < .01:
                continue
            for s in np.linspace(-1.4, 1.4, 9):
                # Strong but smooth far camber: >1 m total height change is
                # intentionally allowed outside the trajectory center.
                z = .01*s+.008*u+.003*u*u+(.16 if u >= curb else 0.)
                points.append([s, u, z])
        return np.asarray(points)

    def test_excludes_wrong_lower_layer_and_preserves_inputs(self):
        record = self.record()
        surface = self.surface()
        low = surface[abs(surface[:, 1]) < .75].copy()
        low[:, 2] -= .18
        augmented = np.concatenate([surface, low])
        original = augmented.copy()
        out = repair_profile(augmented, record, 0.)
        self.assertTrue(out['profile_repair']['success'])
        self.assertLess(abs(out['plane'][2]), .003)
        self.assertEqual(out['index'], 82)
        self.assertEqual(record['plane'][2], -.18)
        self.assertTrue(np.array_equal(augmented, original))
        self.assertEqual(out['left_candidates'], [])

    def test_two_central_layers_are_not_averaged(self):
        surface = self.surface()
        lower = surface[abs(surface[:, 1]) < .75].copy()
        lower[:, 2] -= .12
        out = repair_profile(np.concatenate([surface, lower]), self.record(), 0.)
        self.assertTrue(out['profile_repair']['success'])
        self.assertLess(abs(out['plane'][2]), .006)

    def test_far_camber_and_measured_curb_step_are_preserved(self):
        out = repair_profile(self.surface(), self.record(), 0.)
        self.assertTrue(out['profile_repair']['success'])
        u, z = out['profile_u'], out['profile_z']
        near = int(np.argmin(abs(u-14.3)))
        far = int(np.argmin(abs(u-14.5)))
        self.assertGreater(z[far]-z[near], .15)
        self.assertTrue(np.isfinite(z[np.argmin(abs(u-17.9))]))
        self.assertGreater(z[np.argmin(abs(u-17.9))], 1.)

    def test_missing_bins_are_not_synthesized(self):
        out = repair_profile(self.surface(missing=3.1), self.record(), 0.)
        index = int(np.argmin(abs(out['profile_u']-3.1)))
        self.assertTrue(np.isnan(out['profile_z'][index]))
        self.assertEqual(out['profile_support'][index], 0)
        self.assertEqual(out['profile_source_indices'][index], [])

    def test_profile_indices_reference_real_measured_points(self):
        surface = self.surface()
        out = repair_profile(surface, self.record(), 0.)
        for i, ids in enumerate(out['profile_source_indices']):
            if ids:
                corrected = surface[ids, 2]-out['plane'][0]*surface[ids, 0]
                self.assertAlmostEqual(out['profile_z'][i], float(np.median(corrected)), places=9)

    def test_absent_ground_stays_unknown(self):
        out = repair_profile(np.array([[0., 0., .5], [1., 0., .5]]), self.record(), 0.)
        self.assertFalse(out['profile_repair']['success'])
        self.assertFalse(np.isfinite(out['profile_z']).any())

    def test_rank_one_central_samples_are_usable(self):
        s = np.linspace(-1.4, 1.4, 30)
        surface = np.column_stack((s, np.zeros(len(s)), .01*s))
        out = repair_profile(surface, self.record(), 0.)
        self.assertTrue(out['profile_repair']['success'])
        self.assertAlmostEqual(out['plane'][0], .01, places=6)
        self.assertAlmostEqual(out['plane'][1], 0., places=6)


if __name__ == '__main__':
    unittest.main()
