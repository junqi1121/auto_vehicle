"""Standalone small synthetic branch checks using the real curb core.

Run: python3 -B test_branch_geometry.py
No real map, bag, model, GPU, environment installation, or external file is used.
Workspace runtime and ResourceGuard are activated before importing NumPy.
"""

import os
import sys
import time
import unittest


def main():
    sys.dont_write_bytecode = True
    os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
    from workspace_runtime import activate
    activate()
    from resource_guard import GuardConfig, ResourceGuard
    with ResourceGuard(GuardConfig(cpu_threads=1)) as guard:
        guard.wait_if_busy()
        import json
        import numpy as np
        from branch_geometry import detect_branches
        from curb_geometry import CurbConfig, analyze_section, refine_section_sequence

        last_checkpoint = [time.monotonic()]
        def checkpoint(force=False):
            elapsed = time.monotonic()-last_checkpoint[0]
            if force or elapsed >= .10:
                guard.checkpoint(elapsed)
                last_checkpoint[0] = time.monotonic()
            else:
                guard.check_stop()

        class BranchGeometryTests(unittest.TestCase):
            @classmethod
            def setUpClass(cls):
                # Main road: x-directed, six meters wide. Branch: y-directed,
                # four meters wide, no trajectory samples along that branch.
                x, y = np.meshgrid(np.arange(-12., 12.01, .15),
                                   np.arange(-6., 22.01, .15))
                road = (np.abs(y) <= 3.) | ((np.abs(x) <= 2.) & (y >= 3.))
                z = np.where(road, 0., .12)
                cls.surface = np.column_stack([x.ravel(), y.ravel(), z.ravel()])
                corners = []
                for a in np.arange(-12., 12.01, .15):
                    for z in (.02, .07, .12):
                        corners.append([a, -3., z])
                        if abs(a) > 2.1:
                            corners.append([a, 3., z])
                for a in np.arange(3., 22.01, .15):
                    for z in (.02, .07, .12):
                        corners.extend([[-2., a, z], [2., a, z]])
                cls.corner = np.asarray(corners)

            def setUp(self):
                guard.wait_if_busy()
                last_checkpoint[0] = time.monotonic()
                self.records = []
                for i, x in enumerate(range(-10, 11)):
                    opening = abs(x) <= 2
                    self.records.append({
                        'center': np.array([x, 0., 2.05]),
                        'forward': np.array([1., 0.]), 'lateral': np.array([0., 1.]),
                        'chain_id': 0, 's': float(i), 'index': i,
                        'plane': np.array([0., 0., 0.]),
                        'road_left': float('nan') if opening else 3., 'road_right': -3.,
                        'left_valid': not opening, 'right_valid': True,
                        'valid': not opening, 'geometric_valid': not opening,
                        'interpolated': False,
                    })

            def tearDown(self):
                checkpoint(force=True)

            def run_search(self, surface=None, corner=None, exclusions=None):
                surface = self.surface if surface is None else surface
                corner = self.corner if corner is None else corner
                def query(center, radius):
                    self.assertLessEqual(radius, 18.)
                    selected = []
                    for points in (surface, corner):
                        delta = points[:, :2]-np.asarray(center)[:2]
                        selected.append(points[(delta[:, 0]**2+delta[:, 1]**2) <= radius**2])
                    return selected
                accepted, diagnostics = detect_branches(
                    self.records, query, analyze_section, refine_section_sequence,
                    {'curb': CurbConfig(), 'exclusion_polygons': exclusions or []},
                    checkpoint)
                # Audit output must remain serializable without NaN extensions.
                json.dumps(diagnostics, allow_nan=False)
                return accepted, diagnostics

            def test_connected_t_branch_without_driven_trajectory_is_accepted(self):
                accepted, diagnostics = self.run_search()
                self.assertEqual(diagnostics['accepted_branches'], 1)
                self.assertGreaterEqual(len(accepted), 6)
                self.assertGreaterEqual(accepted[-1]['s']-accepted[0]['s'], 5.)
                self.assertLessEqual(accepted[-1]['s'], 18.)
                self.assertTrue(all(r['valid'] and not r['interpolated'] for r in accepted))
                self.assertTrue(all(r['branch_side'] == 'left' for r in accepted))
                self.assertTrue(all(r['center'][1] > 3. for r in accepted))
                self.assertTrue(all(3. <= r['road_left']-r['road_right'] <= 20. for r in accepted))
                # The source opening and source trajectory are untouched.
                self.assertFalse(self.records[10]['left_valid'])
                self.assertTrue(np.isnan(self.records[10]['road_left']))
                self.assertTrue(all(r['center'][1] == 0. for r in self.records))

            def test_missing_paired_corners_is_rejected_with_audit_reason(self):
                accepted, diagnostics = self.run_search(corner=np.empty((0, 3)))
                self.assertFalse(accepted)
                self.assertGreater(diagnostics['query_count'], 0)
                self.assertEqual(diagnostics['candidates'][0]['reason'],
                                 'no_same_layer_paired_corner_directions')

            def test_disconnected_flat_platform_is_rejected(self):
                # Leave a >0.9 m unsampled gap between main road and branch.
                surface = self.surface[~((self.surface[:, 1] > 1.) & (self.surface[:, 1] < 2.))]
                accepted, diagnostics = self.run_search(surface=surface)
                self.assertFalse(accepted)
                self.assertEqual(diagnostics['candidates'][0]['reason'],
                                 'no_continuous_same_layer_ground_from_main')

            def test_elevated_roof_layer_is_rejected(self):
                surface, corner = self.surface.copy(), self.corner.copy()
                surface[surface[:, 1] > 1., 2] += 2.
                corner[corner[:, 1] > 1., 2] += 2.
                accepted, diagnostics = self.run_search(surface=surface, corner=corner)
                self.assertFalse(accepted)
                self.assertEqual(diagnostics['candidates'][0]['reason'],
                                 'no_continuous_same_layer_ground_from_main')

            def test_thin_exclusion_crossing_between_sections_is_rejected(self):
                # The 10-cm-long polygon lies between 1-m stations: checking
                # only sampled centers would miss it, but swept corridors must not.
                polygon = {'points': [[-.02, 7.1], [.02, 7.1], [.02, 7.2], [-.02, 7.2]]}
                accepted, diagnostics = self.run_search(exclusions=[polygon])
                self.assertFalse(accepted)
                trials = diagnostics['candidates'][0]['trials']
                self.assertTrue(trials)
                self.assertTrue(any(t['stop_reason'] == 'branch_corridor_intersects_exclusion'
                                    for t in trials))

            def test_less_than_five_meters_of_real_bilateral_support_is_rejected(self):
                # Keep the low platform, but end both curb traces early.
                corner = self.corner[self.corner[:, 1] < 7.]
                accepted, diagnostics = self.run_search(corner=corner)
                self.assertFalse(accepted)
                self.assertGreater(diagnostics['query_count'], 1)
                self.assertTrue(diagnostics['candidates'][0]['trials'])
                self.assertTrue(all(t['reliable_length'] < 5.
                                    for t in diagnostics['candidates'][0]['trials']))

            def test_unconnected_platform_does_not_create_an_opening_seed(self):
                for record in self.records:
                    record.update(road_left=3., left_valid=True, valid=True, geometric_valid=True)
                accepted, diagnostics = self.run_search()
                self.assertFalse(accepted)
                self.assertEqual(diagnostics['reason'], 'no_bracketed_main_road_openings')
                self.assertEqual(diagnostics['query_count'], 0)

        suite = unittest.defaultTestLoader.loadTestsFromTestCase(BranchGeometryTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        return 0 if result.wasSuccessful() else 1


if __name__ == '__main__':
    sys.exit(main())
