"""Independent all-point review of exported vehicle cleanup products."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time

def main():
 out=ROOT/'outputs_vehicle_remnant_clean';oldout=ROOT/'outputs_road_overhead_clean';diag=ROOT/'outputs_vehicle_remnant'
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from pcd_io import read_pcd
  new=read_pcd(out/'GlobalMap_XYZRGB_clean.pcd');old=read_pcd(oldout/'GlobalMap_XYZRGB_clean.pcd')
  raw=read_pcd(ROOT/'pcd2/GlobalMap.pcd')
  newids=np.load(out/'source_indices.npy',mmap_mode='r');oldids=np.load(oldout/'source_indices.npy',mmap_mode='r')
  newmask=np.load(out/'removal_mask.npy',mmap_mode='r');oldmask=np.load(oldout/'removal_mask.npy',mmap_mode='r')
  selected=np.load(out/'additional_removed_source_indices.npy');expected=np.load(diag/'independent_expected_additional_ids_r040.npy')
  assert np.array_equal(np.sort(selected),np.sort(expected)) and len(selected)==466
  delta=newmask&~oldmask
  assert np.array_equal(np.flatnonzero(delta),np.sort(selected))
  assert np.all(newmask[oldmask])
  assert new.dtype.names==('x','y','z','rgb') and new.dtype.itemsize==16
  assert len(new)==len(old)-len(selected)==len(newids)
  blue_before=blue_after=0;offset=0
  for start in range(0,len(old),100000):
   began=time.monotonic();end=min(start+100000,len(old));i=oldids[start:end]
   keep=~delta[i];chunk=old[start:end];nextn=int(keep.sum())
   assert np.array_equal(newids[offset:offset+nextn],i[keep])
   assert np.array_equal(new[offset:offset+nextn].view('<u4'),chunk[keep].view('<u4'))
   for name in ['x','y','z']:
    assert np.array_equal(new[name][offset:offset+nextn].view('<u4'),raw[name][i[keep]].view('<u4'))
   rgb0=chunk['rgb'].view('<u4');rgb1=new['rgb'][offset:offset+nextn].view('<u4')
   assert np.all((rgb1==255)|(rgb1==0xff0000))
   blue_before+=int((rgb0==255).sum());blue_after+=int((rgb1==255).sum())
   offset+=nextn;guard.checkpoint(time.monotonic()-began)
  assert offset==len(new) and blue_before==blue_after==357827
  assert np.array_equal(np.flatnonzero(~newmask),newids)
  with np.load(diag/'independent_east_vehicle_component_r040.npz') as a:
   lowids=a['source_indices'][(~a['previous_removed'])&(a['height']<=.25)]
  assert len(lowids)==14 and not newmask[lowids].any()
  with np.load(diag/'east_roi.npz') as a:
   p=a['points'];h=a['height'];ids=a['source_indices'];previous=a['previous_removed']
  trunk=(p[:,0]>-59.3)&(p[:,0]<-58.5)&(p[:,1]>122)&(p[:,1]<128)&(h>.25)&(h<2.5)&~previous
  assert int(trunk.sum())==2464 and not newmask[ids[trunk]].any()
  stamps=json.loads((out/'input_stamps.json').read_text())
  for path,value in stamps.items():
   q=ROOT/path;assert [q.stat().st_size,q.stat().st_mtime_ns]==value
  removed=read_pcd(out/'Removed_Vehicle_Points.pcd');original_full=read_pcd(ROOT/'outputs_parked_road/full/GlobalMap_XYZRGB.pcd')
  assert np.array_equal(removed.view('<u4'),original_full[selected].view('<u4'))
  with np.load(out/'labels.npz') as a:
   assert len(a['label'])==len(new) and int((a['label']==2).sum())==blue_after
  report=dict(status='passed',previous_points=len(old),output_points=len(new),removed_exact_reviewed_vehicle_points=len(selected),retained_blue=blue_after,
              all_retained_xyzrgb_bitwise_equal_to_previous=True,all_retained_xyz_bitwise_equal_to_original=True,
              all_ordered_source_indices_verified=True,all_previous_removals_preserved=True,
              no_changes_outside_exact_reviewed_component=True,nearby_tree_trunk_points_preserved=2464,
              low_uncertain_component_points_preserved=14,inferred_layer_and_historical_inputs_unchanged=True,
              removed_cloud_matches_selected_original_records=True)
  (out/'independent_product_review.json').write_text(json.dumps(report,indent=2)+'\n')
  print(json.dumps(report,indent=2))
if __name__=='__main__':main()
