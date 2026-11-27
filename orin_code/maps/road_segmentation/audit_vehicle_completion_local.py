"""Independent finite-scope and curb-protection audit of saved decisions."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from scipy.spatial import cKDTree
  out=ROOT/'outputs_vehicle_completion';a=np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz');p=a['points'];ids=a['source_indices']
  d=np.load(out/'local_decisions.npz');c=json.loads((ROOT/'vehicle_completion_constraint.json').read_text());v=np.load(out/'inferred_geometry.npz')
  origin=np.array(c['coordinate_origin_xy']);xy=p[:,:2]-origin;x,y=xy[:,0],xy[:,1]
  floor=np.c_[np.ones(len(p)),x,y,x*x,x*y,y*y]@np.array(c['road_coefficients']);dz=p[:,2]-floor
  cx=c['curb_coefficients'][0]+c['curb_coefficients'][1]*(p[:,1]-125);dc=p[:,0]-cx
  ch=c['curb_top_height_coefficients'][0]+c['curb_top_height_coefficients'][1]*(p[:,1]-125)
  inside=(p[:,1]>=c['repair_y'][0])&(p[:,1]<=c['repair_y'][1])&(dc>=c['road_curb_inset_m'])&(p[:,0]<=c['repair_east_x'])
  changed=d['after']!=d['before'];delta=d['remove']!=d['previous_remove'];new=d['remove']&~d['previous_remove'];restored=d['previous_remove']&~d['remove']
  uncertain=inside&(dc<=.17)&(dz<=ch+.035)&(d['before']!=2)&~d['previous_remove']&(dz>c['object_min_height_m'])
  road=v['road'];curb=v['curb'];rxy=road[:,:2]-origin;rx,ry=rxy[:,0],rxy[:,1]
  rf=np.c_[np.ones(len(road)),rx,ry,rx*rx,rx*ry,ry*ry]@np.array(c['road_coefficients'])
  rcx=c['curb_coefficients'][0]+c['curb_coefficients'][1]*(road[:,1]-125)
  measured=p[(d['after']==2)&~d['remove']];dist=cKDTree(measured[:,:2]).query(road[:,:2])[0]
  ambiguous_clearance=cKDTree(p[uncertain,:2]).query(road[:,:2])[0] if np.any(uncertain) else np.full(len(road),float('inf'))
  checks=dict(inferred_road_preserves_ambiguous_curb_footprints=bool(np.all(ambiguous_clearance>.10-2e-5)),original_index_mapping=bool(np.array_equal(ids,d['source_indices'])),
    finite_patch_only=bool(not np.any((changed|delta)&~inside)),blue_retained=bool(not np.any(d['remove']&(d['before']==2))),
    nonroad_labels_outside_patch_unchanged=bool(np.array_equal(d['after'][~inside],d['before'][~inside])),
    curb_ambiguity_preserved=bool(not np.any(d['remove'][uncertain])),removed_points_are_nonblue=bool(not np.any(d['before'][new]==2)),
    restored_are_ground=bool(np.all((d['after'][restored]==2)&(abs(dz[restored])<=c['ground_tolerance_m']))),
    inferred_road_within_scope=bool(np.all((road[:,1]>=c['repair_y'][0]-1e-5)&(road[:,1]<=c['repair_y'][1]+1e-5)&(road[:,0]>=rcx+c['road_curb_inset_m']-1e-5)&(road[:,0]<=c['repair_east_x']+1e-5))),
    inferred_road_model=bool(np.all(abs(road[:,2]-rf)<2e-5)),inferred_road_clearance=bool(np.all(dist>c['road_measured_clearance_m']-2e-5)),
    inferred_curb_not_blue=bool(np.all(np.isin(v['curb_kind'],[2,3]))))
  report=dict(status='passed' if all(checks.values()) else 'failed',checks=checks,points_audited=len(p),additional_removed=int(new.sum()),restored_measured_ground=int(restored.sum()),measured_road_recovered=int(changed.sum()),
   preserved_ambiguous_curb_ids=ids[uncertain].tolist(),inferred_road_count=len(road),inferred_curb_count=len(curb),
   removed_height_range=[float(dz[new].min()),float(dz[new].max())],minimum_removed_roadward_curb_distance=float(dc[new].min()),minimum_inferred_road_measured_clearance=float(dist.min()),minimum_inferred_road_ambiguous_curb_xy_clearance=float(ambiguous_clearance.min()))
  (out/'independent_local_audit.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));assert all(checks.values())
if __name__=='__main__':main()
