"""Contract tests for closed semantic area limits through the existing overlay.

These limits are segmentation-derived planning boundaries, not measurements of
physical curb height. No planner, ROS master, or vehicle motion is involved.
"""
import math
import unittest

from road_boundary_grid import BoundaryError, BoundaryIndex, GridGeometry
from road_boundary_grid import overlay_cells


def document(loops):
    return {
        'schema_version': 1,
        'frame_id': 'map',
        'kind': 'traversable_area_limit',
        'segments': [
            dict(id='loop_%d' % i, xyz=[list(p) + [0.] for p in vertices],
                 source='synthetic labeled-road footprint', status='inferred',
                 confidence=.7, planner_enabled=True,
                 kind='traversable_area_limit')
            for i, vertices in enumerate(loops)]}


def geometry(yaw=0.):
    return GridGeometry(50, 50, .2, (0., 0., 0.),
                        (0., 0., math.sin(yaw / 2.), math.cos(yaw / 2.)), 'map')


def reachable(data, width, start):
    """Eight-neighbour motion deliberately permits diagonal corner cutting."""
    pending, visited = [start], {start}
    height = len(data) // width
    while pending:
        cell = pending.pop()
        x, y = cell % width, cell // width
        for nx in range(max(0, x - 1), min(width, x + 2)):
            for ny in range(max(0, y - 1), min(height, y + 2)):
                adjacent = ny * width + nx
                if adjacent not in visited and data[adjacent] != 100:
                    visited.add(adjacent)
                    pending.append(adjacent)
    return visited


class TraversableAreaOverlayTests(unittest.TestCase):
    outer = [(1., 1.), (9., 1.), (9., 9.), (1., 9.), (1., 1.)]
    hole = [(4., 4.), (4., 6.), (6., 6.), (6., 4.), (4., 4.)]

    def test_closed_outer_and_inner_limits_prevent_eight_neighbor_crossing(self):
        source = [-1] * 2500
        output, _ = overlay_cells(BoundaryIndex(document([self.outer, self.hole])),
                                  geometry(), source)
        start_inside = 12 * 50 + 12
        reached = reachable(output, 50, start_inside)
        self.assertIn(12 * 50 + 37, reached)
        self.assertNotIn(25 * 50 + 25, reached)  # nonroad island
        self.assertNotIn(0, reached)             # outside mapped road
        self.assertEqual(source, [-1] * 2500)
        self.assertEqual(output[0], -1)          # no clearing / exterior fill
        self.assertEqual(output[25 * 50 + 25], -1)

    def test_no_connector_between_disconnected_closed_components(self):
        first = [(1., 1.), (3., 1.), (3., 3.), (1., 3.), (1., 1.)]
        second = [(7., 7.), (9., 7.), (9., 9.), (7., 9.), (7., 7.)]
        output, _ = overlay_cells(BoundaryIndex(document([first, second])),
                                  geometry(), [-1] * 2500)
        self.assertEqual(output[25 * 50 + 25], -1)
        self.assertEqual(output[20 * 50 + 20], -1)

    def test_semantic_inference_remains_explicit_not_physical_confirmation(self):
        doc = document([self.outer])
        index = BoundaryIndex(doc)
        self.assertEqual(index.inferred_count, 1)
        self.assertEqual(doc['segments'][0]['kind'], 'traversable_area_limit')
        # Disabling all semantic inference must be reported invalid rather than
        # silently publishing a supposedly constrained obstacle grid.
        with self.assertRaises(BoundaryError):
            BoundaryIndex(doc, enable_inferred=False)

    def test_loop_winding_and_rotated_grid_leave_same_boundary_cells(self):
        doc = document([self.outer, self.hole])
        forward, _ = overlay_cells(BoundaryIndex(doc), geometry(), [-1] * 2500)
        reverse, _ = overlay_cells(BoundaryIndex(document([
            list(reversed(self.outer)), list(reversed(self.hole))])),
            geometry(), [-1] * 2500)
        self.assertEqual(forward, reverse)
        rotated = geometry(.59)
        rotated_doc = document([
            [rotated.map_xy((p[0] / .2, p[1] / .2)) for p in vertices]
            for vertices in (self.outer, self.hole)])
        transformed, _ = overlay_cells(BoundaryIndex(rotated_doc), rotated,
                                       [-1] * 2500)
        self.assertEqual(forward, transformed)

    def test_live_obstacle_inside_area_is_preserved(self):
        source = [-1] * 2500
        source[12 * 50 + 12] = 100
        source[15 * 50 + 15] = 69
        output, _ = overlay_cells(BoundaryIndex(document([self.outer])),
                                  geometry(), source)
        self.assertEqual(output[12 * 50 + 12], 100)
        self.assertEqual(output[15 * 50 + 15], 69)


if __name__ == '__main__':
    unittest.main(verbosity=2)
