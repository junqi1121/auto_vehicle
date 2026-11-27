"""Vehicle cleanup safeguards: original connectivity, trees, curb, and scope."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import unittest

class VehicleRemnantTests(unittest.TestCase):
    def setUp(self):
        self.config=dict(scope_xy=[[-1.,3.],[-1.,1.]],component_min_height_m=.2,
                         component_max_height_m=1.85,delete_min_height_m=.25,
                         connection_radius_m=.40,seed_xyz=[0.,0.,.5],maximum_seed_distance_m=.5)
        self.car=np.array([[x,0.,.5] for x in np.arange(0,1.01,.2)])
        self.trunk=np.array([[2.,0.,z] for z in np.arange(.2,2.51,.1)])
    def call(self,p,rgb=None,old=None,floor=None):
        if rgb is None:rgb=np.full(len(p),0xff0000,np.uint32)
        if old is None:old=np.zeros(len(p),bool)
        if floor is None:floor=np.zeros(len(p))
        return select_vehicle_remnant(p,rgb,old,floor,self.config)
    def test_separate_tree_preserved(self):
        p=np.vstack([self.car,self.trunk]);remove,body,_=self.call(p)
        self.assertTrue(remove[:len(self.car)].all())
        self.assertFalse(body[len(self.car):].any())
    def test_previously_deleted_bridge_preserves_original_component(self):
        old=np.array([False,True,True,True,True,False])
        remove,body,_=self.call(self.car,old=old)
        self.assertTrue(body.all());self.assertEqual(remove.tolist(),[True,False,False,False,False,True])
    def test_low_curb_returns_preserved_at_exact_threshold(self):
        p=np.vstack([self.car,[[0.,0.,.25],[0.,0.,.2]]])
        remove,body,e=self.call(p)
        self.assertTrue(body[-2:].all());self.assertFalse(remove[-2:].any())
        self.assertEqual(e['protected_low_remaining_points'],2)
    def test_blue_coincident_body_point_preserved(self):
        p=np.vstack([self.car,[[0.,0.,.5]]]);rgb=np.full(len(p),0xff0000,np.uint32);rgb[-1]=255
        remove,body,_=self.call(p,rgb=rgb)
        self.assertFalse(remove[-1]);self.assertFalse(body[-1])
    def test_unknown_surface_height_not_deleted(self):
        p=np.vstack([self.car,[[0.,0.,.6]]]);floor=np.zeros(len(p));floor[-1]=np.nan
        remove,body,_=self.call(p,floor=floor)
        self.assertFalse(body[-1]);self.assertFalse(remove[-1])
    def test_outside_reviewed_scope_preserved(self):
        p=np.vstack([self.car,[[1.2,0.,.5]]]);self.config['scope_xy'][0][1]=1.1
        remove,body,_=self.call(p)
        self.assertFalse(remove[-1]);self.assertFalse(body[-1])
    def test_idempotent_cleanup_keeps_old_mask(self):
        remove,body,_=self.call(self.car,old=np.ones(len(self.car),bool))
        self.assertTrue(body.all());self.assertFalse(remove.any())
    def test_no_seed_near_reviewed_vehicle_rejected(self):
        with self.assertRaises(ValueError):self.call(self.trunk)
    def test_empty_region_is_safe_noop(self):
        remove,body,e=self.call(np.empty((0,3)))
        self.assertEqual(len(remove),0);self.assertEqual(e['additional_removed'],0)
    def test_floor_relative_height_not_absolute_global_z(self):
        p=self.car.copy();p[:,2]+=20.
        self.config['seed_xyz'][2]+=20.
        remove,_,_=self.call(p,floor=np.full(len(p),20.))
        self.assertTrue(remove.all())

if __name__=='__main__':
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from vehicle_remnant_filter import select_vehicle_remnant
        unittest.main(verbosity=2)
