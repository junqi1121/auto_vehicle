#!/usr/bin/env python3
"""Independently audit selected measured rows, finite scope and tree buffers."""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd,xyz_array
        out=ROOT/'outputs_floating_noise'
        with np.load(out/'roi.npz') as a:
            p=a['points'];ids=a['source_indices'];rgb=a['rgb']
        with np.load(out/'road_only_decisions.npz') as a:
            remove=a['remove'];decision_ids=a['source_indices'];foot=a['footprint']
            connected=a['ground_connected'];stored_z=a['road_z']
        assert np.array_equal(ids,decision_ids)
        assert np.all(np.diff(ids)>0)
        chosen=ids[remove];q=p[remove]
        assert len(chosen)==395
        assert np.all(rgb[remove]==0xff0000)
        assert not connected[remove].any()
        original=read_pcd(ROOT/'pcd2/GlobalMap.pcd')
        full=read_pcd(ROOT/'outputs_parked_road/full/GlobalMap_XYZRGB.pcd')
        for first in range(0,len(ids),100000):
            began=time.monotonic();take=ids[first:first+100000]
            np.testing.assert_array_equal(p[first:first+100000],xyz_array(original[take]))
            np.testing.assert_array_equal(rgb[first:first+100000],full['rgb'][take].view('<u4'))
            guard.checkpoint(time.monotonic()-began)
        prior_mask=np.load(ROOT/'outputs_parked_road/removal_mask.npy',mmap_mode='r')
        assert not prior_mask[chosen].any()
        original_foot=np.load(ROOT/'outputs_road_height_clean/road_footprint_mask.npy',mmap_mode='r')
        assert original_foot[chosen].all()
        scope=(q[:,0]>=-153)&(q[:,0]<=-35)&(q[:,1]>=137)&(q[:,1]<=167)
        assert scope.all() and foot[remove].all()
        clean=read_pcd(ROOT/'outputs_parked_road/GlobalMap_XYZRGB_clean.pcd')
        clean_ids=np.load(ROOT/'outputs_parked_road/source_indices.npy',mmap_mode='r')
        loc=np.searchsorted(clean_ids,chosen)
        np.testing.assert_array_equal(clean_ids[loc],chosen)
        np.testing.assert_array_equal(xyz_array(clean[loc]),q)
        assert np.all(clean['rgb'][loc].view('<u4')==0xff0000)
        # Distinct 12-neighbor median check supplements production's 8 neighbors.
        began=time.monotonic()
        blue=p[rgb==255];tree=cKDTree(blue[:,:2]);_,j=tree.query(q[:,:2],k=12)
        independent_z=np.median(blue[j,2],axis=1);dz=q[:,2]-independent_z
        assert np.all(dz>1.65) and np.all(dz<2.25)
        guard.checkpoint(time.monotonic()-began)
        began=time.monotonic()
        tree=cKDTree(p[(rgb==0xff0000)&connected]);support=tree.query(q)[0]
        assert (support>2.).all()
        coeff=np.asarray(json.loads((out/'roi_report.json').read_text())['diagnostic_ground_plane'])
        high=(rgb==0xff0000)&(p[:,2]-p[:,:2].dot(coeff[:2])-coeff[2]>=2.5)
        tree=cKDTree(p[high,:2]);canopy=tree.query(q[:,:2])[0]
        assert (canopy>1.5).all()
        guard.checkpoint(time.monotonic()-began)
        review=dict(status='passed',selected_points=len(chosen),all_roi_original_xyz_and_colors_verified=len(ids),
                    removed_outside_saved_road_footprint=0,removed_outside_finite_scope=0,removed_blue=0,
                    selected_already_removed_points=0,ground_connected_selected=0,
                    original_source_index_mapping_verified=True,current_clean_map_mapping_verified=True,
                    nearest_grounded_red_distance_m=float(support.min()),nearest_canopy_projection_distance_m=float(canopy.min()),
                    independently_estimated_road_height_range_m=[float(dz.min()),float(dz.max())],
                    maximum_floor_estimator_difference_m=float(np.max(np.abs(independent_z-stored_z[remove]))),
                    protected_high_red_returns=int(high.sum()),
                    review_note='Selected points are the low residual stripe. All high returns and projected canopy buffers remain. All earlier off-road candidates are excluded.',
                    limitation='Tree protection is supported by connectivity and geometric buffers; the static point cloud does not provide semantic ground truth for every return.')
        (out/'independent_road_only_selection_review.json').write_text(json.dumps(review,indent=2)+'\n')
        print(json.dumps(review,indent=2),flush=True)


if __name__=='__main__':main()
