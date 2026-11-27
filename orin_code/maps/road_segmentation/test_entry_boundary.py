"""Small guarded regressions for the user-confirmed entry curb correction."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
GUARD=ResourceGuard({'cpu_threads':1})
GUARD.wait_if_busy()

import copy
import json
import time
import unittest
import numpy as np
from refine_entry_boundary import apply_entry_boundary

CONFIG=json.loads((ROOT/'entry_boundary_constraint.json').read_text())


def classify(xyz, labels):
    return apply_entry_boundary(np.asarray(xyz,dtype=float),
                                np.asarray(labels,dtype=np.uint8),CONFIG)


def points_across_each_side(offsets):
    """Use actual curved entry segments, with + offsets to platform side."""
    polygon=np.asarray(CONFIG['road_polygon_xy'])
    points=[]
    for chain in CONFIG['entry_chains']:
        indices=chain['polygon_vertex_indices']
        a,b=polygon[indices[2:4]]
        direction=(b-a)/np.linalg.norm(b-a)
        normal=np.array([direction[1],-direction[0]])
        center=(a+b)/2.
        for distance in offsets:
            points.append([*(center+distance*normal),1.])
    return points


class EntryBoundaryTests(unittest.TestCase):
    def setUp(self):
        GUARD.wait_if_busy()
        self.started=time.monotonic()

    def tearDown(self):
        GUARD.checkpoint(time.monotonic()-self.started)

    def test_both_inherited_platform_lobes_are_vetoed(self):
        xyz=points_across_each_side([.35,-.4])
        after,reason,side,scope,inside,_=classify(xyz,[2]*4)
        np.testing.assert_array_equal(after,[1,2,1,2])
        np.testing.assert_array_equal(reason,[1,0,1,0])
        np.testing.assert_array_equal(side,[1,0,2,0])
        np.testing.assert_array_equal(inside,[False,True,False,True])
        self.assertTrue(scope.all())

    def test_curb_band_is_unknown_without_widening_the_existing_margin(self):
        xyz=points_across_each_side([-.1,-.25])
        after,reason=classify(xyz,[2]*4)[:2]
        np.testing.assert_array_equal(after,[0,2,0,2])
        np.testing.assert_array_equal(reason,[2,0,2,0])

    def test_old_nonroad_and_unknown_are_unchanged_and_no_blue_is_added(self):
        xyz=points_across_each_side([.35,-.1,-.4])
        labels=np.asarray([0,1,0,1,0,1],dtype=np.uint8)
        after,reason=classify(xyz,labels)[:2]
        np.testing.assert_array_equal(after,labels)
        self.assertFalse(reason.any())
        self.assertFalse((after==2).any())

    def test_bottom_plot_edge_remains_open_above_and_below_y144(self):
        xyz=[[x,y,1.] for y in [143.,143.5,143.999,144.,144.01,144.15]
             for x in [-138.,-136.,-134.]]
        after,reason=classify(xyz,[2]*len(xyz))[:2]
        np.testing.assert_array_equal(after,np.full(len(xyz),2))
        self.assertFalse(reason.any())

    def test_outside_patch_points_are_unchanged(self):
        xyz=[[-144.,149.,1.],[-126.,148.,1.],[-140.,143.9,1.],
             [-130.,143.9,1.],[-141.,151.,1.]]
        labels=[2,2,2,2,2]
        after,reason,_,scope,_,_=classify(xyz,labels)
        np.testing.assert_array_equal(after,labels)
        self.assertFalse(scope.any())
        self.assertFalse(reason.any())

    def test_finite_entry_top_does_not_extend_over_adjacent_boundary(self):
        # This point is beyond the left chain's upper cap, while still in scope.
        # It belongs to a separate curb section, not this patch's entry return.
        after,reason,_,scope,inside,_=classify([[-141.8,149.55,1.]],[2])
        self.assertTrue(scope[0])
        self.assertFalse(inside[0])
        np.testing.assert_array_equal(after,[2])
        np.testing.assert_array_equal(reason,[0])

    def test_green_vertices_and_input_arrays_are_bitwise_unchanged(self):
        source=json.loads((ROOT/'surface_continuity_constraint.json').read_text())
        np.testing.assert_array_equal(
            np.asarray(CONFIG['road_polygon_xy'],dtype=np.float64).view(np.uint64),
            np.asarray(source['road_polygon_xy'],dtype=np.float64).view(np.uint64))
        before_config=copy.deepcopy(CONFIG)
        points=np.asarray(points_across_each_side([.35,-.1,-.4]),dtype=float)
        labels=np.full(len(points),2,dtype=np.uint8)
        previous_points=points.copy(); previous_labels=labels.copy()
        apply_entry_boundary(points,labels,CONFIG)
        np.testing.assert_array_equal(points.view(np.uint64),previous_points.view(np.uint64))
        np.testing.assert_array_equal(labels,previous_labels)
        self.assertEqual(CONFIG,before_config)


if __name__=='__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        GUARD.close()
