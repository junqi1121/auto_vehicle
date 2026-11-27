#!/usr/bin/env python3
"""Persist curb-continuation witnesses and bounded elevated-object diagnostics.

This only reads the shared parked-road ROI and writes diagnostic artifacts. It
does not change point labels, fit lines, or exported point clouds.
"""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy import ndimage
        folder=ROOT/'outputs_parked_road'
        measured=json.loads((folder/'measured_parked_curbs.json').read_text())
        line=measured['boundaries']['right']['line_x_per_y_intercept']
        witnesses=[]
        for y in [-52.,-50.,-48.,-44.]:
            record=next(r for r in measured['measurements'] if r['y']==y)
            candidate=record['right_two_planes'][0]
            x,yy=candidate['xy']; expected=float(np.polyval(line,yy))
            offset=float(x-expected)
            witnesses.append({
                'station_y_m':y,'estimated_edge_xy_m':[x,yy],
                'expected_edge_x_from_visible_curb_line_m':expected,
                'offset_from_visible_curb_line_m':offset,
                'step_m':candidate['step_m'],
                'inside_raw_points':candidate['lower']['raw_points'],
                'inside_inlier_cells':candidate['lower']['cells'],
                'inside_plane_roughness_m':candidate['lower']['roughness_m'],
                'inside_plane_coefficients_tangent_normal_constant':candidate['lower']['coeff'],
                'outside_raw_points':candidate['higher']['raw_points'],
                'outside_inlier_cells':candidate['higher']['cells'],
                'outside_plane_roughness_m':candidate['higher']['roughness_m'],
                'outside_plane_coefficients_tangent_normal_constant':candidate['higher']['coeff'],
                'corner_returns':candidate['corner_points'],
                'accepted_as_continuation_support':abs(offset)<=.18,
                'reason':('Two independent surface planes agree with the curb continuation; direct CornerMap edge is occluded.' if abs(offset)<=.18 else 'Reject: apparent step deviates from the visible straight curb line in the parked-car area.'),
            })
        evidence={'source':'measured_parked_curbs.json','read_only_diagnostic':True,
                  'right_curb_line_x_per_y_intercept':line,
                  'visible_corner_curb_witness_station_y_m':[r['y'] for r in measured['measurements'] if r['right']],
                  'candidate_profile_longitudinal_half_window_m':.9,
                  'candidate_inside_normal_band_m':[-.95,-.20],
                  'candidate_outside_normal_band_m':[.20,.95],
                  'continuation_line_consistency_tolerance_m':.18,
                  'suggested_finite_repair_y_m':[-53.,-8.],
                  'scope_reason':'The south endpoint is supported by the y=-52 two-plane witness; the north endpoint is adjacent to visible curb witnesses at y=-6 and a two-plane witness at y=-8. Intermediate supports at y=-48,-44,-32,-30,-28 constrain the same straight curb.',
                  'suggested_inward_footprint_margin_m':.15,
                  'witnesses':witnesses}
        (folder/'right_curb_occlusion_witnesses.json').write_text(json.dumps(evidence,indent=2))
        print(json.dumps(evidence,indent=2),flush=True)
        began=time.monotonic()
        d=np.load(folder/'roi.npz');p=d['points'][:,:3];residual=d['residual']
        left=measured['boundaries']['left']['line_x_per_y_intercept']
        low=np.polyval(left,p[:,1])+.15; high=np.polyval(line,p[:,1])-.15
        inside=(p[:,1]>=-53)&(p[:,1]<=-8)&(p[:,0]>low)&(p[:,0]<high)
        # A diagnostic envelope around vehicle bodies. Existing central-road
        # reference heights are approximate; no object is removed by this file.
        object_band=inside&(residual>.30)&(residual<2.7)
        ids=np.flatnonzero(object_band);points=p[ids]
        resolution=.30;origin=np.array([-150.,-54.])
        cells=np.floor((points[:,:2]-origin)/resolution).astype(int)
        shape=tuple(cells.max(axis=0)+2)
        occupied=np.zeros(shape,bool);occupied[cells[:,0],cells[:,1]]=True
        linked=ndimage.binary_closing(occupied,structure=np.ones((3,3)))|occupied
        components,count=ndimage.label(linked,np.ones((3,3)))
        compid=components[cells[:,0],cells[:,1]]
        decisions_path=folder/'local_decisions.npz'
        decisions=np.load(decisions_path) if decisions_path.exists() else None
        if decisions is not None:
            if not np.array_equal(decisions['source_indices'],d['source_indices']):
                raise RuntimeError('The new floor diagnostic and ROI do not have matching source indices')
            new_floor=decisions['floor']
        reviewed_groups=[];reviewed_component_ids=[]
        objects=[]
        for index in range(1,count+1):
            group=ids[compid==index]
            if len(group)<80:continue
            q=p[group];extent=np.ptp(q[:,:2],axis=0)
            # A broad low-profile cluster rather than a lone pole, with a
            # longitudinal vehicle-sized footprint. Shapes remain diagnostic.
            if extent[0]<.9 or extent[1]<1.5:continue
            rr=residual[group]
            vehicle_sized=bool(extent[0]<=3.0 and extent[1]<=6.5)
            description={'cluster_id':int(index),'point_count_in_diagnostic_band':int(len(group)),
                'xy_min_m':q[:,:2].min(axis=0).tolist(),'xy_max_m':q[:,:2].max(axis=0).tolist(),
                'xy_extent_m':extent.tolist(),'raw_z_quantiles_0_50_95_100_m':np.quantile(q[:,2],[0,.5,.95,1]).tolist(),
                'reference_road_height_residual_quantiles_0_50_95_100_m':np.quantile(rr,[0,.5,.95,1]).tolist(),
                'points_more_than_1_7_m_above_reference':int((rr>1.7).sum()),
                'vehicle_sized_xy_extent':vehicle_sized,
                'interpretation':('Vehicle-like bounded elevated cluster inside the road; geometric diagnosis only, not an independently verified semantic car label.' if vehicle_sized else 'Broad merged component: do not treat this bounding box as one car or apply an object deletion rule to the entire box.')}
            if decisions is not None:
                dz=q[:,2]-new_floor[group]
                red=decisions['after'][group]!=2
                permitted=decisions['inside'][group]
                remaining=~decisions['remove'][group]&~decisions['previous_removed'][group]
                description['new_floor_residual_quantiles_0_50_95_100_m']=np.quantile(dz,[0,.5,.95,1]).tolist()
                description['new_floor_points_above_1_7_m']=int((dz>1.7).sum())
                description['new_floor_remaining_red_inside_above_1_7_through_1_9_m']=int((red&permitted&remaining&(dz>1.7)&(dz<=1.9)).sum())
            if index in (4,7):
                if not vehicle_sized:
                    raise RuntimeError('Reviewed component no longer has the expected bounded vehicle dimensions')
                reviewed_groups.append(group)
                reviewed_component_ids.append(np.full(len(group),index,dtype=np.int16))
            objects.append(description)
        objects.sort(key=lambda r:r['xy_min_m'][1])
        (folder/'elevated_road_clusters.json').write_text(json.dumps({
            'roi_y_m':[-53,-8],'reference_height_note':'Residual uses existing nearest trajectory local plane, not the new fitted road surface; height thresholds require checking against the new road model.',
            'diagnostic_height_band_m':[.3,2.7],'xy_grid_m':resolution,'closing_radius_cells':1,'clusters':objects},indent=2))
        if len(reviewed_groups)!=2:
            raise RuntimeError('Both previously reviewed vehicle-sized components must be recovered')
        reviewed=np.concatenate(reviewed_groups)
        cluster_ids=np.concatenate(reviewed_component_ids)
        original_ids=d['source_indices'][reviewed]
        order=np.argsort(original_ids)
        if len(np.unique(original_ids))!=len(original_ids):
            raise RuntimeError('Reviewed components overlap unexpectedly')
        export={'source_indices':original_ids[order],
                'cluster_id':cluster_ids[order],
                'roi_index':reviewed[order],
                'reviewed_cluster_ids':np.array([4,7],dtype=np.int16),
                'selection_note':np.array('Exact original returns belonging to reviewed connected components 4 and 7 only. These are not bounding-box masks. Component 1 is excluded.')}
        if decisions is not None:
            export['new_floor_residual_m']=(p[reviewed,2]-new_floor[reviewed])[order]
        np.savez(folder/'reviewed_vehicle_clusters.npz',**export)
        guard.checkpoint(time.monotonic()-began)
        print('ELEVATED_CLUSTERS',json.dumps(objects,indent=2),flush=True)


if __name__=='__main__':main()
