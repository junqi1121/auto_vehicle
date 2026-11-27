"""Behavior checks for the actual final-stage local correction entry."""
from workspace_runtime import activate
activate()
import unittest
from resource_guard import GuardConfig, ResourceGuard


class LocalCurbCorrectionTests(unittest.TestCase):
    def setUp(self):
        self.config = {'vertices_xy': [[0, 2], [0, 0], [-2, 0]],
                       'scope_polygon': [[-3, -1], [1, -1], [1, 2], [-3, 2]],
                       'boundary_margin_m': .1, 'uncertain_segments': []}

    def run_points(self, points, labels):
        import numpy as np
        from refine_curved_curb import apply_curb
        return apply_curb(np.asarray(points, dtype=float),
                          np.asarray(labels, dtype=np.uint8), self.config)

    def test_island_veto_preserves_uphill_branch_and_main_road(self):
        # Both road witnesses have higher Z than the point on the island.
        labels, reason, _, _ = self.run_points(
            [[-.3, 1, 1.4], [.3, 1, 1.5], [-1, -.3, 1.8]], [2, 2, 2])
        self.assertEqual(labels.tolist(), [1, 2, 2])
        self.assertEqual(reason.tolist(), [1, 0, 0])

    def test_ambiguous_connection_is_unknown_not_confirmed_nonroad(self):
        self.config['uncertain_segments'] = [1]
        labels, reason, _, _ = self.run_points([[-1, .3, 2]], [2])
        self.assertEqual((int(labels[0]), int(reason[0])), (0, 3))

    def test_curb_band_is_red_unknown(self):
        labels, reason, _, _ = self.run_points([[.05, 1, 2]], [2])
        self.assertEqual((int(labels[0]), int(reason[0])), (0, 2))

    def test_prior_red_labels_and_scope_and_finite_endpoints(self):
        labels, reason, _, _ = self.run_points(
            [[-.3, 1, 2], [-.4, 1, 2], [-4, 1, 2], [-.3, 3, 2]], [0, 1, 2, 2])
        self.assertEqual(labels.tolist(), [0, 1, 2, 2])
        self.assertFalse(reason.any())


if __name__ == '__main__':
    with ResourceGuard(GuardConfig(cpu_threads=1)) as guard:
        guard.wait_if_busy()
        unittest.main()
