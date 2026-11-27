"""Geometry regression checks for planner-facing physical boundary products."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
GUARD=ResourceGuard({'cpu_threads':1})
import json
import unittest
import numpy as np
from pcd_io import read_pcd, xyz_array
from build_road_boundaries import cap_crossings, resample_line


class PhysicalBoundaryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.out=ROOT/'outputs_road_boundary'
        cls.document=json.loads((cls.out/'boundary_segments.json').read_text())
        cls.segments=cls.document['segments']

    def test_open_road_connections_have_no_enabled_crossing(self):
        caps=self.document['metadata']['ignored_edit_caps']
        self.assertEqual(cap_crossings(self.segments,caps),[])
        # Deliberate review-polygon closure and a transverse crossing must fail.
        cap=dict(vertices=[[0,0],[10,0]],reason='open road')
        for points in ([[0,0,0],[10,0,0]],[[5,-2,0],[5,2,0]]):
            bad=dict(id='closed_review_polygon',planner_enabled=True,
                     xyz=resample_line(points).tolist())
            self.assertTrue(cap_crossings([bad],[cap]))
        # A curb along the side of an open road remains legal.
        side=dict(id='side',planner_enabled=True,xyz=[[0,-2,0],[0,2,0]])
        self.assertEqual(cap_crossings([side],[cap]),[])

    def test_uncertain_and_nonroad_holes_never_create_planner_walls(self):
        uncertain=[s for s in self.segments if s['status']=='uncertain']
        self.assertTrue(uncertain)
        self.assertTrue(all(not s['planner_enabled'] for s in uncertain))
        for s in self.segments:
            if s['planner_enabled'] and s['source'].startswith('outputs_geometry'):
                self.assertGreaterEqual(s['independent_support_span_m'],5.)
                self.assertGreaterEqual(len(s['section_indices']),6)
                self.assertTrue(np.all(np.diff(s['section_indices'])==1))
        allowed={'curved_curb_constraint.json','entry_boundary_constraint.json',
                 'east_access_constraint.json','lawn_boundary_constraint.json',
                 'parked_road_constraint.json','vehicle_completion_constraint.json',
                 'outputs_geometry/sections.json'}
        self.assertTrue(all(s['source'].split(':')[0] in allowed for s in self.segments))

    def test_pointcloud_and_provenance_are_row_aligned(self):
        review=read_pcd(self.out/'Boundary_Review.pcd')
        enabled=read_pcd(self.out/'Road_Boundary.pcd')
        inferred=read_pcd(self.out/'Road_Boundary_Inferred.pcd')
        p=np.load(self.out/'boundary_point_provenance.npz')
        self.assertEqual(review.dtype.names,('x','y','z','rgb'))
        self.assertEqual(len(review),len(p['source_index']))
        self.assertTrue(np.array_equal(review[p['planner_enabled']],enabled))
        self.assertTrue(np.array_equal(review[p['status']==2],inferred))
        self.assertTrue((p['source_index']==-1).all())
        expected=np.concatenate([np.asarray(s['xyz'],np.float32) for s in self.segments])
        self.assertTrue(np.array_equal(xyz_array(review),expected))
        for i,s in enumerate(self.segments):
            self.assertEqual(int((p['segment_index']==i).sum()),len(s['xyz']))

    def test_physical_heights_and_point_spacing(self):
        for s in self.segments:
            p=np.asarray(s['xyz'])
            self.assertTrue(np.isfinite(p).all())
            self.assertLessEqual(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).max(),.100001)
        # Repaired curb follows the known sloping road; it is not an artificial
        # vertical wall or a zero-height XY outline.
        car=next(s for s in self.segments if s['id']=='vehicle_occluded_curb')
        self.assertEqual(car['status'],'inferred')
        self.assertGreater(np.ptp(np.asarray(car['xyz'])[:,2]),.08)
        self.assertFalse(self.document['metadata']['wall_height_added'])
        self.assertFalse(self.document['metadata']['vehicle_inflation_added'])


if __name__=='__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        GUARD.close()
