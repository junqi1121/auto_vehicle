"""Independent all-record audit of measured and composite PCD products."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time

def main():
 out=ROOT/'outputs_vehicle_completion'
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from pcd_io import read_pcd
  raw=read_pcd(ROOT/'pcd2/GlobalMap.pcd');oldfull=read_pcd(ROOT/'outputs_parked_road/full/GlobalMap_XYZRGB.pcd')
  full=read_pcd(out/'full/GlobalMap_XYZRGB.pcd');measured=read_pcd(out/'GlobalMap_XYZRGB_clean.pcd');combined=read_pcd(out/'GlobalMap_XYZRGB_completed.pcd')
  oldmask=np.load(ROOT/'outputs_vehicle_remnant_clean/removal_mask.npy',mmap_mode='r');mask=np.load(out/'removal_mask.npy',mmap_mode='r')
  index=np.load(out/'source_indices.npy',mmap_mode='r');origins=np.load(out/'completed_origin.npy',mmap_mode='r');cindex=np.load(out/'completed_source_indices.npy',mmap_mode='r')
  with np.load(out/'full/labels.npz') as a:lab=a['label'];recovery=a['vehicle_completion_recovery']
  with np.load(ROOT/'outputs_parked_road/full/labels.npz') as a:oldlab=a['label']
  with np.load(out/'labels.npz') as a:mlab=a['label']
  with np.load(out/'local_decisions.npz') as a:
   lid=a['source_indices'];before=a['before'];after=a['after'];removed=a['remove'];oldremoved=a['previous_remove']
  expected_changed=np.sort(lid[before!=after]);expected_removed=np.sort(lid[removed&~oldremoved]);expected_restored=np.sort(lid[oldremoved&~removed])
  assert len(raw)==len(full)==10342198 and len(measured)==10251245 and len(combined)==10253519
  changed_chunks=[];color_chunks=[];added_chunks=[];restored_chunks=[];blue=0
  for records in (full,measured,combined):assert records.dtype.names==('x','y','z','rgb') and records.dtype.itemsize==16
  for first in range(0,len(raw),100000):
   began=time.monotonic();last=min(first+100000,len(raw))
   for name in ('x','y','z'):
    assert np.array_equal(full[name][first:last].view('<u4'),raw[name][first:last].view('<u4'))
   chunk=lab[first:last];old=oldlab[first:last]
   rgb=full['rgb'][first:last].view('<u4');oldrgb=oldfull['rgb'][first:last].view('<u4')
   assert np.array_equal(rgb,np.where(chunk==2,255,0xff0000).astype('<u4'))
   changed_chunks.append(np.flatnonzero(chunk!=old)+first);color_chunks.append(np.flatnonzero(rgb!=oldrgb)+first)
   assert np.array_equal(recovery[first:last]>0,chunk!=old)
   assert not np.any(mask[first:last]&(old==2));assert not np.any((chunk!=old)&(old==2))
   added_chunks.append(np.flatnonzero(mask[first:last]&~oldmask[first:last])+first)
   restored_chunks.append(np.flatnonzero(oldmask[first:last]&~mask[first:last])+first)
   blue+=int((chunk==2).sum());guard.checkpoint(time.monotonic()-began)
  assert np.array_equal(np.concatenate(changed_chunks),expected_changed) and len(expected_changed)==36
  assert np.array_equal(np.concatenate(color_chunks),expected_changed)
  assert np.array_equal(np.concatenate(added_chunks),expected_removed) and len(expected_removed)==28
  assert np.array_equal(np.concatenate(restored_chunks),expected_restored) and len(expected_restored)==11
  assert blue==357863 and np.array_equal(index,np.flatnonzero(~mask))
  assert np.array_equal(np.load(out/'removed_source_indices.npy',mmap_mode='r'),np.flatnonzero(mask))
  assert len(mlab)==len(measured)
  for first in range(0,len(measured),100000):
   began=time.monotonic();last=min(first+100000,len(measured));ix=index[first:last]
   assert np.array_equal(measured[first:last].view('<u4'),full[ix].view('<u4'))
   assert np.array_equal(mlab[first:last],lab[ix])
   assert np.array_equal(combined[first:last].view('<u4'),measured[first:last].view('<u4'))
   assert np.array_equal(cindex[first:last],ix) and np.all(origins[first:last]==0)
   guard.checkpoint(time.monotonic()-began)
  # Every existing point outside the finite patch has unchanged metadata/color/mask.
  config=json.loads((ROOT/'vehicle_completion_constraint.json').read_text())
  with np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz') as a:p=a['points'];ids=a['source_indices'];h=a['height'];previous=a['previous_removed']
  changes=np.unique(np.r_[expected_changed,expected_removed,expected_restored]);q=np.c_[raw['x'][changes],raw['y'][changes],raw['z'][changes]]
  cx=config['curb_coefficients'][0]+config['curb_coefficients'][1]*(q[:,1]-125)
  assert np.all((q[:,0]>=cx+config['road_curb_inset_m'])&(q[:,0]<=config['repair_east_x'])&(q[:,1]>=config['repair_y'][0])&(q[:,1]<=config['repair_y'][1]))
  trunks=(p[:,0]>-59.3)&(p[:,0]<-58.5)&(p[:,1]>122)&(p[:,1]<128)&(h>.25)&(h<2.5)&~previous
  assert int(trunks.sum())==2464 and not mask[ids[trunks]].any()
  assert np.array_equal(full[ids[trunks]].view('<u4'),oldfull[ids[trunks]].view('<u4'))
  ambiguous=np.array([8288400,8472688]);assert not mask[ambiguous].any()
  assert np.array_equal(full[ambiguous].view('<u4'),oldfull[ambiguous].view('<u4'))
  prior=read_pcd(ROOT/'outputs_parked_road/Inferred_Road_Surface.pcd');local=read_pcd(out/'Inferred_Local_Road.pcd');curb=read_pcd(out/'Inferred_Curb.pcd');roads=read_pcd(out/'Inferred_Road_Surface.pcd')
  with np.load(out/'inferred_geometry.npz') as a:roadxyz=a['road'];curbxyz=a['curb'];curb_kind=a['curb_kind'];road_distance=a['road_distance'];curb_distance=a['curb_distance']
  assert len(prior)==1098 and len(local)==745 and len(curb)==431 and len(roads)==1843
  for name in ('x','y','z'):
   ax=('x','y','z').index(name)
   assert np.array_equal(local[name].view('<u4'),roadxyz[:,ax].view('<u4'))
   assert np.array_equal(curb[name].view('<u4'),curbxyz[:,ax].view('<u4'))
   assert np.array_equal(roads[name][:1098].view('<u4'),prior[name].view('<u4'))
   assert np.array_equal(roads[name][1098:].view('<u4'),local[name].view('<u4'))
  assert np.all(local['rgb'].view('<u4')==0x00ffff) and np.all(roads['rgb'].view('<u4')==0x00ffff)
  assert np.all(curb['rgb'].view('<u4')==0xffa500)
  offset=len(measured)
  for origin,layer,color in [(1,prior,255),(2,local,255),(3,curb,0xff0000)]:
   n=len(layer);part=combined[offset:offset+n]
   for name in ('x','y','z'):assert np.array_equal(part[name].view('<u4'),layer[name].view('<u4'))
   assert np.all(part['rgb'].view('<u4')==color)
   assert np.all(origins[offset:offset+n]==origin) and np.all(cindex[offset:offset+n]==-1)
   offset+=n
  assert offset==len(combined)==len(cindex)==len(origins)
  with np.load(out/'inferred_road_provenance.npz') as a:
   assert np.all(a['source_index']==-1) and np.all(a['is_inferred']) and len(a['source_index'])==len(roads)
   assert np.array_equal(a['origin'],np.r_[np.ones(1098,'u1'),np.full(745,2,'u1')])
   assert np.array_equal(a['local_nearest_measured_blue_xy_m'],road_distance)
  with np.load(out/'inferred_curb_provenance.npz') as a:
   assert np.all(a['source_index']==-1) and np.all(a['is_inferred']) and len(a['source_index'])==len(curb)
   assert np.array_equal(a['kind'],curb_kind) and np.array_equal(a['nearest_measured_curb_xyz_m'],curb_distance)
   assert bool(a['top_cap_width_is_approximate'])
  stamps=json.loads((out/'export_input_stamps.json').read_text())
  for path,value in stamps.items():
   f=ROOT/path;assert [f.stat().st_size,f.stat().st_mtime_ns]==value
  # Header/body checks independent of writer metadata.
  for f,n in [(out/'full/GlobalMap_XYZRGB.pcd',len(full)),(out/'GlobalMap_XYZRGB_clean.pcd',len(measured)),(out/'GlobalMap_XYZRGB_completed.pcd',len(combined)),(out/'Inferred_Local_Road.pcd',len(local)),(out/'Inferred_Curb.pcd',len(curb)),(out/'Inferred_Road_Surface.pcd',len(roads))]:
   with f.open('rb') as stream:
    header=[]
    while True:
     line=stream.readline();assert line;header.append(line.strip())
     if line.startswith(b'DATA'):break
    offset=stream.tell()
   assert b'FIELDS x y z rgb' in header and b'SIZE 4 4 4 4' in header and b'TYPE F F F F' in header and b'DATA binary' in header
   assert f.stat().st_size==offset+16*n
  report=dict(status='passed',full_original_points=len(full),full_xyz_bitwise_original_order=True,full_label_and_color_changes=36,measured_points=len(measured),measured_blue=blue,
   additional_removed_red=28,restored_measured_ground=11,all_measured_records_and_indices_verified=True,all_previous_blue_retained=True,
   changes_outside_finite_patch=0,neighbor_tree_trunk_points_preserved=2464,ambiguous_curb_ids_preserved=ambiguous.tolist(),
   combined_points=len(combined),combined_measured_prefix_bitwise_equal=True,combined_inferred_layout=[{'origin':1,'points':1098,'source_index':-1},{'origin':2,'points':745,'source_index':-1},{'origin':3,'points':431,'source_index':-1}],
   separated_inferred_coordinates_colors_provenance_verified=True,all_headers_binary_xyzrgb_float32=True,input_stamps_unchanged=True)
  (out/'independent_export_audit.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if __name__=='__main__':main()
