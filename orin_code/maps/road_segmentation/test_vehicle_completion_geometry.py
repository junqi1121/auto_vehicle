"""Geometry invariants for finite vehicle repair and separated inference."""
from workspace_runtime import activate
ROOT=activate()
import unittest
from resource_guard import ResourceGuard

class VehicleCompletionGeometryTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.np=np
        self.c=dict(coordinate_origin_xy=[0.,125.],road_coefficients=[0.,0.,0.,0.,0.,0.],
                    curb_coefficients=[0.,0.],curb_top_height_coefficients=[.14,0.],
                    repair_y=[124.,126.],repair_east_x=2.,road_curb_inset_m=.08,
                    ground_tolerance_m=.045,object_min_height_m=.075,object_max_height_m=1.85,
                    road_grid_m=.1,road_measured_clearance_m=.11,curb_along_grid_m=.08,
                    curb_measured_clearance_m=.055,curb_uncertainty_distance_m=.17,
                    curb_uncertainty_height_margin_m=.035)

    def test_quadratic_preserves_camber_and_grade(self):
        from vehicle_completion_geometry import road_z
        self.c['road_coefficients']=[1.,.02,.03,.004,.005,.006]
        self.np.testing.assert_allclose(road_z([[2.,128.]],self.c),[1.+.04+.09+.016+.03+.054])

    def test_finite_patch_keeps_curb_and_outside_unchanged(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[0.,125.,.13],[-.1,125.,.14],[1.,123.9,.4],[1.,126.1,.4],[2.1,125.,.4]])
        lab=self.np.array([0,1,0,1,0],dtype='u1');old=self.np.array([0,0,1,0,0],bool)
        after,remove,_=measured_decisions(p,lab,old,self.c)
        self.np.testing.assert_array_equal(after,lab);self.np.testing.assert_array_equal(remove,old)

    def test_car_body_removed_without_recoloring(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[1.,125.,.15],[1.,125.,1.6],[1.,125.,2.1]])
        lab=self.np.array([1,0,1],dtype='u1')
        after,remove,_=measured_decisions(p,lab,self.np.zeros(3,bool),self.c)
        self.np.testing.assert_array_equal(after,lab);self.np.testing.assert_array_equal(remove,[True,True,False])

    def test_uncertain_low_curb_returns_preserved_but_higher_vehicle_removed(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[.15,125.,.13],[.15,125.,.20],[.18,125.,.13]])
        lab=self.np.array([0,1,0],'u1');old=self.np.zeros(3,bool)
        after,remove,e=measured_decisions(p,lab,old,self.c)
        self.np.testing.assert_array_equal(after,lab)
        self.np.testing.assert_array_equal(remove,[False,True,True])

    def test_tree_trunk_outside_curb_and_canopy_above_limit_preserved(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[-.8,125.,.4],[-.8,125.,1.5],[-.8,125.,3.],[1.,125.,2.5],[1.,127.,.4]])
        lab=self.np.ones(len(p),'u1');old=self.np.zeros(len(p),bool)
        after,remove,_=measured_decisions(p,lab,old,self.c)
        self.np.testing.assert_array_equal(after,lab);self.np.testing.assert_array_equal(remove,old)

    def test_original_blue_never_removed(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[.5,125.,0.],[1.,125.,.2],[1.5,125.,0.]])
        after,remove,_=measured_decisions(p,self.np.full(3,2,'u1'),self.np.zeros(3,bool),self.c)
        self.assertFalse(remove.any());self.assertTrue((after==2).all())

    def test_low_supported_ground_restored_from_old_removal(self):
        from vehicle_completion_geometry import measured_decisions
        xx,yy=self.np.meshgrid(self.np.linspace(.6,1.4,5),self.np.linspace(124.6,125.4,5))
        p=self.np.c_[xx.ravel(),yy.ravel(),self.np.zeros(xx.size)]
        lab=self.np.full(len(p),2,'u1');lab[12]=1;old=self.np.zeros(len(p),bool);old[12]=True
        after,remove,_=measured_decisions(p,lab,old,self.c)
        self.assertEqual(after[12],2);self.assertFalse(remove[12]);self.assertEqual(int((after!=lab).sum()),1)

    def test_isolated_low_return_is_not_confirmed_ground(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.array([[1.,125.,.02]])
        after,remove,_=measured_decisions(p,self.np.array([1],'u1'),self.np.array([False]),self.c)
        self.assertEqual(after[0],1);self.assertFalse(remove[0])

    def test_linear_support_is_not_sufficient_road_surface(self):
        from vehicle_completion_geometry import measured_decisions
        p=self.np.c_[self.np.linspace(.6,1.4,12),self.np.full(12,125.),self.np.zeros(12)]
        lab=self.np.ones(12,'u1');after,_,_=measured_decisions(p,lab,self.np.zeros(12,bool),self.c)
        self.np.testing.assert_array_equal(after,lab)

    def inference(self):
        from vehicle_completion_geometry import infer_missing_surfaces
        p=self.np.array([[1.,125.,0.],[0.,124.,.14],[0.,126.,.14]])
        return infer_missing_surfaces(p,self.np.array([2,0,0],'u1'),self.np.zeros(3,bool),self.c)

    def test_inferred_road_is_only_in_finite_road_patch(self):
        from vehicle_completion_geometry import road_patch,road_z
        road,_,_=self.inference()
        self.assertTrue(road_patch(road[:,:2],self.c).all())
        self.np.testing.assert_allclose(road[:,2],road_z(road[:,:2],self.c),atol=1.e-6)

    def test_inferred_road_does_not_duplicate_measured_blue(self):
        road,_,e=self.inference()
        distance=self.np.linalg.norm(road[:,:2]-[1.,125.],axis=1)
        self.assertTrue((distance>.11-1.e-6).all());self.assertTrue((e['road_distance']>.11).all())

    def test_inferred_curb_face_and_cap_remain_separate_from_road(self):
        road,curb,e=self.inference();face=curb[e['curb_kind']==2];cap=curb[e['curb_kind']==3]
        self.assertGreater(len(face),0);self.assertGreater(len(cap),0)
        self.np.testing.assert_allclose(face[:,0],0.,atol=1.e-6)
        self.assertTrue(((face[:,2]>=-1.e-6)&(face[:,2]<=.14+1.e-6)).all())
        self.assertTrue((cap[:,0]<0).all());self.np.testing.assert_allclose(cap[:,2],.14,atol=1.e-6)
        self.assertTrue((road[:,0]>.08).all())

    def test_inferred_curb_does_not_duplicate_measured_curb(self):
        _,curb,e=self.inference()
        d0=self.np.linalg.norm(curb-[0.,124.,.14],axis=1);d1=self.np.linalg.norm(curb-[0.,126.,.14],axis=1)
        self.assertTrue((self.np.minimum(d0,d1)>.055-1.e-5).all())
        self.assertTrue((e['curb_distance']>.055).all())

    def test_inferred_road_does_not_cover_uncertain_curb_footprint(self):
        from vehicle_completion_geometry import infer_missing_surfaces
        p=self.np.array([[1.,125.,0.],[0.,124.,.14],[0.,126.,.14],[.15,125.,.13]])
        road,_,_=infer_missing_surfaces(p,self.np.array([2,0,0,1],'u1'),self.np.zeros(4,bool),self.c)
        d=self.np.linalg.norm(road[:,:2]-[.15,125.],axis=1)
        self.assertTrue((d>.10-1e-5).all())

    def test_inference_does_not_mutate_measured_arrays(self):
        from vehicle_completion_geometry import infer_missing_surfaces
        p=self.np.array([[1.,125.,0.],[0.,124.,.14],[0.,126.,.14]])
        lab=self.np.array([2,0,1],'u1');remove=self.np.zeros(3,bool)
        pp=p.copy();ll=lab.copy();rr=remove.copy();infer_missing_surfaces(p,lab,remove,self.c)
        self.np.testing.assert_array_equal(p,pp);self.np.testing.assert_array_equal(lab,ll);self.np.testing.assert_array_equal(remove,rr)

if __name__=='__main__':
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy();unittest.main()
