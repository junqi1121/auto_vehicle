#!/usr/bin/env python3
"""Export the reviewed road-only floating strip cleanup as a separate map."""
from workspace_runtime import activate
ROOT=activate()
import datetime
import json
import logging
import resource
import shutil
import time
from resource_guard import ResourceGuard


def main():
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    diagnostic=ROOT/'outputs_floating_noise';out=ROOT/'outputs_road_overhead_clean'
    previous=ROOT/'outputs_parked_road';baseline=previous/'full'
    out.mkdir(exist_ok=True)
    began_all=time.monotonic()
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd,xyz_array
        from geometry_products import _header
        from road_cleanup_products import write_clean_subset
        from floating_noise_filter import select_road_floating_strip
        paths=[baseline/'GlobalMap_XYZRGB.pcd',baseline/'labels.npz',previous/'GlobalMap_XYZRGB_clean.pcd',
               previous/'removal_mask.npy',previous/'source_indices.npy',previous/'Inferred_Road_Surface.pcd',
               ROOT/'outputs_road_height_clean/road_footprint_mask.npy',
               diagnostic/'roi.npz',diagnostic/'road_only_decisions.npz',diagnostic/'road_only_selection_report.json',
               ROOT/'road_floating_noise_constraint.json']
        def stamps():return {str(p.relative_to(ROOT)):[p.stat().st_size,p.stat().st_mtime_ns] for p in paths}
        initial=stamps()
        source=read_pcd(baseline/'GlobalMap_XYZRGB.pcd')
        with np.load(baseline/'labels.npz') as a:labels=a['label']
        old_remove=np.load(previous/'removal_mask.npy',mmap_mode='r')
        road=np.load(ROOT/'outputs_road_height_clean/road_footprint_mask.npy',mmap_mode='r')
        with np.load(diagnostic/'road_only_decisions.npz') as a:
            ids=a['source_indices'];selected=a['remove'];footprint=a['footprint'];floor=a['road_z']
            connected=a['ground_connected'];structure_distance=a['grounded_red_distance'];canopy_distance=a['canopy_xy_distance']
        with np.load(diagnostic/'roi.npz') as a:points=a['points'];rgb=a['rgb'];roi_ids=a['source_indices']
        assert np.array_equal(ids,roi_ids) and len(np.unique(ids))==len(ids)
        regenerated=select_road_floating_strip(rgb,footprint,points[:,2]-floor,connected,structure_distance,canopy_distance)
        assert np.array_equal(selected,regenerated)
        chosen=ids[selected]
        assert len(chosen)>0 and np.all(road[chosen]) and np.all(footprint[selected])
        assert not old_remove[chosen].any() and np.all(labels[chosen]!=2)
        assert np.array_equal(xyz_array(source[chosen]).view('<u4'),points[selected].view('<u4'))
        assert np.all(source['rgb'][chosen].view('<u4')==0xff0000)
        remove=np.array(old_remove)
        remove[chosen]=True
        changes=remove^old_remove
        assert int(changes.sum())==len(chosen) and not np.any(changes&~road)
        assert not np.any(remove&(labels==2))
        verification=write_clean_subset(source,labels,remove,out,guard,baseline)
        # Compare the new result directly with the previous cleaned map as
        # well, proving that this operation is deletion only, with no recolor.
        old=read_pcd(previous/'GlobalMap_XYZRGB_clean.pcd')
        old_ids=np.load(previous/'source_indices.npy',mmap_mode='r')
        new=read_pcd(out/'GlobalMap_XYZRGB_clean.pcd')
        offset=0
        for start in range(0,len(old),100000):
            began=time.monotonic();stop=min(len(old),start+100000)
            keep=~changes[old_ids[start:stop]];expected=old[start:stop][keep]
            assert np.array_equal(new[offset:offset+len(expected)].view('<u4'),expected.view('<u4'))
            offset+=len(expected);guard.checkpoint(time.monotonic()-began)
        assert offset==len(new)
        np.save(out/'additional_removed_source_indices.npy',chosen.astype('<u4'))
        np.savez(out/'removed_point_evidence.npz',source_indices=chosen,xyz=points[selected],local_road_z=floor[selected],
                 delta_z=points[selected,2]-floor[selected],grounded_red_distance=structure_distance[selected],
                 canopy_xy_distance=canopy_distance[selected],inside_accepted_road=footprint[selected])
        with (out/'Removed_Floating_Red_Points.pcd').open('wb') as f:
            f.write(_header(len(chosen)));source[chosen].tofile(f)
        shutil.copyfile(diagnostic/'road_only_before_after.png',out/'before_after.png')
        assert initial==stamps(),'historical inputs changed during export'
        selection=json.loads((diagnostic/'road_only_selection_report.json').read_text())
        report=dict(status='completed_road_only_floating_strip_cleanup',
                    current_input=str(previous/'GlobalMap_XYZRGB_clean.pcd'),output=str(out/'GlobalMap_XYZRGB_clean.pcd'),
                    previous_points=len(old),additional_removed_red=len(chosen),output_points=len(new),
                    retained_blue=int((labels==2).sum()),retained_records_bitwise_equal_to_previous=True,
                    deleted_outside_accepted_road=0,deleted_blue=0,deleted_connected_tree_points=0,
                    deleted_above_2_2m=0,all_previous_removals_preserved=True,historical_inputs_unchanged=True,
                    inferred_layer_unchanged=str(previous/'Inferred_Road_Surface.pcd'),
                    selection=selection,verification=verification,
                    elapsed_seconds=time.monotonic()-began_all,peak_rss_gib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/(1024**2),
                    completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    limits=['Only reviewed low floating red stripe directly over accepted main-road footprint was removed.',
                            'All outside-road points, connected tree structures, high returns and canopy protection zones are preserved.',
                            'Ambiguous tree-adjacent low points are retained; earlier off-road component proposals were not applied.'])
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (out/'input_stamps.json').write_text(json.dumps(initial,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ['selection','verification']}),flush=True)


if __name__=='__main__':main()
