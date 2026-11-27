#!/usr/bin/env python3
"""Independent regressions for strict road-only removal and tree protection."""
from workspace_runtime import activate
ROOT=activate()
import unittest
from resource_guard import ResourceGuard


class FloatingStripTests(unittest.TestCase):
    def selection(self, **changes):
        import numpy as np
        from floating_noise_filter import select_road_floating_strip
        n=len(next(iter(changes.values()))) if changes else 1
        data=dict(rgb=np.full(n,0xff0000),footprint=np.ones(n,bool),
                  delta_z=np.full(n,1.9),ground_connected=np.zeros(n,bool),
                  grounded_red_distance=np.full(n,3.),canopy_xy_distance=np.full(n,3.))
        data.update(changes)
        return select_road_floating_strip(**data)

    def test_shared_component_may_not_extend_deletion_off_road(self):
        self.assertEqual(self.selection(footprint=[True,False,False,True]).tolist(),
                         [True,False,False,True])

    def test_blue_and_inferred_cyan_never_removed(self):
        self.assertEqual(self.selection(rgb=[0xff0000,255,65535]).tolist(),[True,False,False])

    def test_ground_connected_tree_is_protected_even_without_other_canopy(self):
        self.assertEqual(self.selection(ground_connected=[True,False]).tolist(),[False,True])

    def test_disconnected_low_branch_under_canopy_is_protected(self):
        self.assertEqual(self.selection(canopy_xy_distance=[0.,1.,1.5,1.501]).tolist(),
                         [False,False,False,True])

    def test_low_branch_next_to_rooted_structure_is_protected(self):
        self.assertEqual(self.selection(grounded_red_distance=[.1,1.9,2.,2.001]).tolist(),
                         [False,False,False,True])

    def test_tree_height_returns_and_ground_are_protected(self):
        self.assertEqual(self.selection(delta_z=[-.1,0.,1.7,1.701,2.2,2.201,10.]).tolist(),
                         [False,False,False,True,True,False,False])

    def test_missing_evidence_never_authorizes_removal(self):
        import numpy as np
        self.assertFalse(self.selection(delta_z=[np.nan,np.inf,-np.inf]).any())
        self.assertFalse(self.selection(grounded_red_distance=[np.nan]).any())
        self.assertFalse(self.selection(canopy_xy_distance=[np.nan]).any())

    def test_point_order_and_batches_do_not_change_selection(self):
        import numpy as np
        dz=np.array([1.9,4.,2.,1.8,0.,2.1])
        footprint=np.array([True,True,False,True,True,True])
        full=self.selection(delta_z=dz,footprint=footprint)
        split=np.r_[self.selection(delta_z=dz[:3],footprint=footprint[:3]),
                    self.selection(delta_z=dz[3:],footprint=footprint[3:])]
        np.testing.assert_array_equal(full,split)
        order=np.array([3,1,0,5,4,2])
        np.testing.assert_array_equal(full[order],self.selection(delta_z=dz[order],footprint=footprint[order]))

    def test_misaligned_evidence_rejected(self):
        with self.assertRaises(ValueError):self.selection(rgb=[0xff0000],footprint=[True,False])


class VoxelConnectivityTests(unittest.TestCase):
    def components(self,points,voxel=1.):
        import numpy as np
        from floating_noise_filter import voxel_components
        return voxel_components(np.asarray(points,float).reshape(-1,3),voxel)

    def test_diagonal_branch_connects_to_trunk(self):
        lab,count=self.components([[0.,0.,0.],[.9,.9,.9],[1.1,1.1,1.1],[2.1,2.1,2.1]])
        self.assertEqual(count,1)
        self.assertEqual(len(set(lab)),1)

    def test_floating_stripe_with_air_gap_remains_disconnected(self):
        lab,count=self.components([[0.,0.,0.],[.9,0.,0.],[0.,0.,2.1],[1.1,0.,2.1],[2.1,0.,2.1]])
        self.assertEqual(count,2)
        self.assertEqual(lab[0],lab[1])
        self.assertNotEqual(lab[0],lab[2])
        self.assertEqual(lab[2],lab[4])

    def test_encoding_does_not_wrap_z_boundaries_into_neighbors(self):
        lab,count=self.components([[0.,0.,0.],[0.,1.,8.],[0.,2.,0.]])
        self.assertEqual(count,3)

    def test_negative_coordinates_duplicates_and_permutation(self):
        import numpy as np
        p=np.array([[-3.9,-3.9,-3.9],[-3.9,-3.9,-3.9],[-3.1,-3.1,-3.1],[5.,5.,5.]])
        lab,count=self.components(p)
        self.assertEqual(count,2)
        order=np.array([3,1,0,2]); perm,_=self.components(p[order])
        np.testing.assert_array_equal(lab[order,None]==lab[None,order],perm[:,None]==perm[None,:])

    def test_empty_invalid_and_nonfinite_clouds(self):
        import numpy as np
        lab,count=self.components([])
        self.assertEqual(count,0);self.assertEqual(len(lab),0)
        with self.assertRaises(ValueError):self.components([[0.,0.,np.nan]])
        with self.assertRaises(ValueError):self.components([[0.,0.,0.]],voxel=0.)


if __name__=='__main__':
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        unittest.main(verbosity=2)
