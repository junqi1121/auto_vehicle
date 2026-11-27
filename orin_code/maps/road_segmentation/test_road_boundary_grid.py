"""Offline geometry and ROS-adapter contract checks; no ROS master required."""
import copy
import math
import types
import unittest

from road_boundary_grid import BoundaryError, BoundaryIndex, GridGeometry
from road_boundary_grid import ValidityGate, overlay_cells, supercover
from road_boundary_grid import validate_topic_routes
from road_boundary_overlay import OverlayNode


def boundary(points, status='confirmed', enabled=True):
    return {'schema_version': 1, 'frame_id': 'map', 'segments': [
        {'id': 'test', 'source': 'measured-test', 'status': status,
         'confidence': .9, 'planner_enabled': enabled, 'xyz': points}]}


def grid(width=10, height=10, yaw=0., origin=(0., 0., 0.), resolution=1.):
    return GridGeometry(width, height, resolution, origin,
                        (0., 0., math.sin(yaw/2.), math.cos(yaw/2.)), 'map')


class GeometryTests(unittest.TestCase):
    def test_rotated_grid_same_cells(self):
        plain, rotated = grid(), grid(yaw=.73, origin=(-62., 145., 4.))
        points = [[.2, 2.3, 0.], [8.9, 7.7, 0.]]
        rotated_points = [list(rotated.map_xy(p))+[p[2]] for p in points]
        a, _ = overlay_cells(BoundaryIndex(boundary(points)), plain, [-1]*100)
        b, _ = overlay_cells(BoundaryIndex(boundary(rotated_points)), rotated, [-1]*100)
        self.assertEqual(a, b)

    def test_diagonal_all_corner_neighbors_and_direction(self):
        cells = supercover((.1, .1), (9.9, 9.9), 10, 10)
        self.assertEqual(cells, supercover((9.9, 9.9), (.1, .1), 10, 10))
        for i in range(10):
            self.assertIn(i*10+i, cells)
            if i:
                self.assertIn((i-1)*10+i, cells)
                self.assertIn(i*10+i-1, cells)

    def test_aligned_boundary_marks_both_sides(self):
        cells = supercover((4., .1), (4., 9.9), 10, 10)
        self.assertEqual(cells, {y*10+x for y in range(10) for x in (3, 4)})

    def test_unchanged_obstacles_unknown_and_input(self):
        source = [-1]*100
        source[0], source[99], source[24] = 100, 63, 0
        before = list(source)
        output, stats = overlay_cells(BoundaryIndex(boundary([[2.5,.1,0],[2.5,8.9,0]])),
                                      grid(), source)
        changed = {i for i in range(100) if output[i] != source[i]}
        self.assertEqual(changed, {y*10+2 for y in range(9)})
        self.assertEqual(source, before)
        self.assertEqual((output[0], output[99], output[24], output[25]), (100,63,0,-1))
        self.assertEqual(stats['new_occupied_cells'], 9)

    def test_huge_line_clipped_without_giant_spatial_bins(self):
        index = BoundaryIndex(boundary([[-1.e9,4.5,0],[1.e9,4.5,0]]))
        output, _ = overlay_cells(index, grid(), [-1]*100)
        self.assertEqual([i for i, v in enumerate(output) if v==100], list(range(40,50)))
        self.assertEqual(len(index.long_edges), 1)

    def test_outside_line_no_changes(self):
        output, _ = overlay_cells(BoundaryIndex(boundary([[-4,-3,0],[-2,20,0]])),
                                  grid(), [-1]*100)
        self.assertEqual(output, [-1]*100)

    def test_margin_touches_outside_without_whole_cell_inflation(self):
        b = BoundaryIndex(boundary([[-.05,.1,0],[-.05,9.9,0]]))
        output, _ = overlay_cells(b, grid(), [-1]*100, margin_m=.1)
        self.assertEqual({i for i, v in enumerate(output) if v==100}, {y*10 for y in range(10)})
        with self.assertRaises(BoundaryError):
            overlay_cells(b, grid(), [-1]*100, margin_m=.21)

    def test_never_connect_separate_segments_across_opening(self):
        doc = boundary([[2.5,0,0],[2.5,3,0]])
        doc['segments'].append(dict(doc['segments'][0], id='b', xyz=[[2.5,7,0],[2.5,10,0]]))
        output, _ = overlay_cells(BoundaryIndex(doc), grid(), [-1]*100)
        self.assertEqual([output[y*10+2] for y in (4,5)], [-1,-1])

    def test_no_enabled_boundary_is_invalid(self):
        for status, enabled, infer in [('uncertain',False,True), ('uncertain',True,True),
                                       ('confirmed',False,True), ('inferred',True,False)]:
            with self.assertRaises(BoundaryError):
                BoundaryIndex(boundary([[0,0,0],[1,1,0]],status,enabled),infer)

    def test_malformed_input_rejected(self):
        for points in ([[0,0,0],[float('nan'),1,0]], [[0,0],[1,1,0]]):
            with self.assertRaises(BoundaryError):
                BoundaryIndex(boundary(points))
        good = BoundaryIndex(boundary([[0,0,0],[1,1,0]]))
        for data in ([-1]*99, [-1]*99+[101], [-1]*99+[1.2]):
            with self.assertRaises(BoundaryError):
                overlay_cells(good, grid(), data)
        for q in ((0,0,0,0), (.1,0,0,math.sqrt(.99))):
            with self.assertRaises(BoundaryError):
                GridGeometry(10,10,1.,(0.,0.,0.),q,'map')
        wrong_frame = grid()
        wrong_frame.frame = 'odom'
        with self.assertRaises(BoundaryError):
            overlay_cells(good, wrong_frame, [-1]*100)


class ValidityTests(unittest.TestCase):
    def test_topic_alias_feedback_rejected_before_publication(self):
        for parameters in ({'~input_grid_topic':'shared', '~output_grid_topic':'/shared'},
                           {'~input_valid_topic':'shared', '~output_valid_topic':'/shared'}):
            advertised = []
            fake = types.SimpleNamespace(
                get_param=lambda key, default: parameters.get(key, default),
                resolve_name=lambda name: '/'+name.lstrip('/'),
                Publisher=lambda *args, **kwargs: advertised.append(args))
            with self.assertRaises(BoundaryError):
                OverlayNode(fake, object, object, object)
            self.assertEqual(advertised, [])
        validate_topic_routes('/in/grid','/in/valid','/out/grid','/out/valid')

    def test_initial_raw_false_and_failed_grid(self):
        gate = ValidityGate()
        self.assertFalse(gate.valid)
        self.assertFalse(gate.set_raw(True))
        self.assertTrue(gate.grid_ok())
        self.assertFalse(gate.set_raw(False))
        self.assertFalse(gate.grid_ok())
        self.assertTrue(gate.set_raw(True))
        self.assertFalse(gate.grid_failed())
        self.assertFalse(gate.set_raw(True))
        self.assertTrue(gate.grid_ok())

    def test_invalid_boundaries_never_become_valid(self):
        gate = ValidityGate(False)
        self.assertFalse(gate.set_raw(True))
        self.assertFalse(gate.grid_ok())

    def make_adapter_fixture(self):
        events = []
        node = OverlayNode.__new__(OverlayNode)
        node.lock = __import__('threading').Lock()
        node.boundary = BoundaryIndex(boundary([[2.5,.1,0],[2.5,8.9,0]]))
        node.gate = ValidityGate()
        node.gate.set_raw(True)
        node.margin, node.max_cells = 0., 500000
        node.Bool = lambda **kwargs: types.SimpleNamespace(**kwargs)
        node.grid_pub = types.SimpleNamespace(publish=lambda m: events.append(('grid',m)))
        node.valid_pub = types.SimpleNamespace(publish=lambda m: events.append(('valid',m.data)))
        node.status = lambda m: events.append(('status',m))
        node.rospy = types.SimpleNamespace(logerr_throttle=lambda *args: None)
        message = types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id='map',seq=42,
                stamp=types.SimpleNamespace(secs=123,nsecs=456)),
            info=types.SimpleNamespace(width=10,height=10,resolution=1.,map_load_time=7,
                origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.,y=0.,z=3.),
                  orientation=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.))),data=[-1]*100)
        return node, message, events

    def test_adapter_publishes_grid_before_true_preserves_header(self):
        node, message, events = self.make_adapter_fixture()
        node.on_grid(message)
        self.assertEqual(events[0][0], 'grid')
        self.assertEqual(events[1], ('valid', True))
        output = events[0][1]
        self.assertIs(output.header,message.header)
        self.assertIs(output.info,message.info)
        self.assertEqual(message.data,[-1]*100)
        events.clear()
        bad = copy.copy(message)
        bad.data = []
        node.on_grid(bad)
        self.assertEqual(events[0],('valid',False))
        self.assertFalse(any(e[0]=='grid' for e in events))
        events.clear()
        node.on_valid(types.SimpleNamespace(data=True))
        self.assertEqual(events[0],('valid',False))

    def test_zero_header_stamp_rejected_without_grid_publication(self):
        node, message, events = self.make_adapter_fixture()
        message.header.stamp = types.SimpleNamespace(secs=0,nsecs=0,to_sec=lambda: 0.)
        node.on_grid(message)
        self.assertEqual(events[0], ('valid',False))
        self.assertFalse(any(e[0]=='grid' for e in events))
        self.assertFalse(node.gate.have_grid)


if __name__ == '__main__':
    unittest.main()
