"""Standalone tiny classifier regressions; no real map or semantic files read.

Run: python3 -B check_geometry_classifier_synthetic.py
"""
from workspace_runtime import activate
activate()

import contextlib
import io
import sys
import unittest
from unittest.mock import patch
from resource_guard import ResourceGuard


def main():
    # Numerical libraries are imported only after process-local limits apply.
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from geometry_pipeline import classify_original_points

        class TinySpatial:
            def __init__(self, points):
                self.points = points

            def indices(self, center, radius):
                delta = self.points[:, :2] - np.asarray(center)[:2]
                return np.flatnonzero(np.sum(delta * delta, axis=1) <= radius * radius)

        class ClassifierChecks(unittest.TestCase):
            def setUp(self):
                self.points = np.array([[0, 0, 0, 10], [0, 0, 1, 20],
                                        [0, 2.5, .15, 30], [2, 0, 0, 40],
                                        [0, 1.95, 0, 50], [0, -1, .03, 60],
                                        [0, 0, -.3, 70]], dtype=np.float32)
                self.original = self.points.view(np.uint32).copy()
                self.points.flags.writeable = False
                self.spatial = TinySpatial(self.points)

            def record(self, height=0.):
                u = np.linspace(-3, 3, 13)
                return {"center": np.array([0., 0., 2.05]), "forward": np.array([1., 0.]),
                        "lateral": np.array([0., 1.]), "profile_u": u,
                        "profile_z": np.where(np.abs(u) > 2, .15, 0.) + height,
                        "plane": np.array([0., 0., height]), "road_left": 2., "road_right": -2.,
                        "valid": True, "confidence": .9, "interpolated": False}

            def classify(self, records, polygons=None):
                with contextlib.redirect_stdout(io.StringIO()):
                    result = classify_original_points(self.points, self.spatial, records,
                                                      polygons or [], guard)
                self.assertTrue(np.array_equal(self.points.view(np.uint32), self.original))
                return result

            def test_originals_and_raised_objects(self):
                labels, confidence, provenance, _ = self.classify([self.record()])
                self.assertEqual(labels.tolist(), [2, 1, 1, 0, 1, 2, 1])
                self.assertEqual(len(labels), len(self.points))
                self.assertTrue(np.all(confidence[labels != 2] == 0))
                self.assertTrue(np.all(provenance[labels == 2] == 1))

            def test_explicit_exclusion_wins(self):
                polygon = [[-.2, -.2], [.2, -.2], [.2, .2], [-.2, .2]]
                labels, confidence, provenance, _ = self.classify([self.record()], [polygon])
                self.assertEqual(int(labels[0]), 1)
                self.assertEqual(float(confidence[0]), 0.)
                self.assertEqual(int(provenance[0]), 0)
                self.assertEqual(int(labels[5]), 2)

            def test_layer_conflict_returns_unknown(self):
                labels, confidence, provenance, stats = self.classify([self.record(), self.record(.3)])
                self.assertEqual(int(labels[0]), 0)
                self.assertEqual(float(confidence[0]), 0.)
                self.assertEqual(int(provenance[0]), 0)
                self.assertGreater(stats["layer_conflict_points_returned_unknown"], 0)

            def test_missing_profile_stays_unknown(self):
                record = self.record()
                record["profile_z"][record["profile_u"] == 0] = np.nan
                labels, _, _, _ = self.classify([record])
                self.assertEqual(int(labels[0]), 0)

            def test_wrong_semantic_values_are_not_consulted(self):
                expected = self.classify([self.record()])[0]
                record = self.record()
                record.update(semantic_label="sidewalk", road_probability=0.,
                              sidewalk_probability=1., prior_road_mask=np.zeros(len(self.points), dtype=bool))
                with patch("numpy.load", side_effect=AssertionError("classifier consulted external semantics")):
                    actual = self.classify([record])[0]
                self.assertTrue(np.array_equal(actual, expected))

        result = unittest.TextTestRunner(verbosity=2).run(
            unittest.defaultTestLoader.loadTestsFromTestCase(ClassifierChecks))
        return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
