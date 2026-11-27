#!/usr/bin/env python3
"""Remove only the screenshot-confirmed east-access vehicle body remnant."""
from workspace_runtime import activate
ROOT=activate()
import datetime
import json
import logging
import resource
import time
from resource_guard import ResourceGuard


def main():
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    diagnostic=ROOT/'outputs_vehicle_remnant';out=ROOT/'outputs_vehicle_remnant_clean'
    previous=ROOT/'outputs_road_overhead_clean';baseline=ROOT/'outputs_parked_road/full'
    out.mkdir(exist_ok=True);started=time.monotonic()
    config=dict(scope_xy=[[-59.,-54.5],[121.5,128.]],component_min_height_m=.20,
                component_max_height_m=1.85,delete_min_height_m=.25,connection_radius_m=.40,
                seed_xyz=[-57.,123.3,.6],maximum_seed_distance_m=.5,
                user_location_xy=[-62.,145.],user_location_radius_m=50.,
                intent='Only confirmed vehicle remnant. Protect nearby tree trunks, curb and all unrelated points.')
    (ROOT/'vehicle_remnant_constraint.json').write_text(json.dumps(config,indent=2)+'\n')
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd,xyz_array
        from vehicle_remnant_filter import select_vehicle_remnant
        from road_cleanup_products import write_clean_subset
        from geometry_products import _header
        paths=[baseline/'GlobalMap_XYZRGB.pcd',baseline/'labels.npz',previous/'GlobalMap_XYZRGB_clean.pcd',
               previous/'removal_mask.npy',previous/'source_indices.npy',diagnostic/'east_roi.npz',
               ROOT/'outputs_parked_road/Inferred_Road_Surface.pcd',
               diagnostic/'independent_east_vehicle_component_r040.npz']
        def stamps():return {str(p.relative_to(ROOT)):[p.stat().st_size,p.stat().st_mtime_ns] for p in paths}
        initial=stamps()
        with np.load(diagnostic/'east_roi.npz') as a:
            p=a['points'];ids=a['source_indices'];rgb=a['rgb'];old_roi=a['previous_removed'];floor=a['road_z']
        selected,body,evidence=select_vehicle_remnant(p,rgb,old_roi,floor,config,guard)
        source=read_pcd(baseline/'GlobalMap_XYZRGB.pcd')
        with np.load(baseline/'labels.npz') as a:labels=a['label']
        old_mask=np.load(previous/'removal_mask.npy',mmap_mode='r')
        assert np.array_equal(old_roi,old_mask[ids])
        chosen=ids[selected]
        assert len(chosen)>0 and not old_mask[chosen].any() and np.all(labels[chosen]!=2)
        assert np.array_equal(xyz_array(source[chosen]).view('<u4'),p[selected].view('<u4'))
        assert np.all(source['rgb'][chosen].view('<u4')==0xff0000)
        # Bind the production component to the separately measured raw car.
        with np.load(diagnostic/'independent_east_vehicle_component_r040.npz') as a:independent_ids=a['source_indices']
        assert np.array_equal(np.sort(ids[body]),np.sort(independent_ids))
        assert np.all(np.linalg.norm(p[selected,:2]-np.array(config['user_location_xy']),axis=1)<=50)
        remove=np.array(old_mask);remove[chosen]=True
        changes=remove^old_mask
        assert int(changes.sum())==len(chosen)
        np.savez(diagnostic/'final_vehicle_decisions.npz',source_indices=ids,remove=selected,raw_vehicle=body,road_z=floor)
        np.save(out/'additional_removed_source_indices.npy',chosen.astype('<u4'))
        np.savez(out/'removed_vehicle_evidence.npz',source_indices=chosen,xyz=p[selected],road_z=floor[selected],
                 height=p[selected,2]-floor[selected],original_vehicle_source_indices=ids[body])
        with (out/'Removed_Vehicle_Points.pcd').open('wb') as f:
            f.write(_header(len(chosen)));source[chosen].tofile(f)
        verification=write_clean_subset(source,labels,remove,out,guard,baseline)
        old=read_pcd(previous/'GlobalMap_XYZRGB_clean.pcd');old_ids=np.load(previous/'source_indices.npy',mmap_mode='r')
        new=read_pcd(out/'GlobalMap_XYZRGB_clean.pcd');offset=0
        for first in range(0,len(old),100000):
            began=time.monotonic();last=min(first+100000,len(old));keep=~changes[old_ids[first:last]]
            expected=old[first:last][keep]
            assert np.array_equal(expected.view('<u4'),new[offset:offset+len(expected)].view('<u4'))
            offset+=len(expected);guard.checkpoint(time.monotonic()-began)
        assert offset==len(new)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,3,figsize=(15,9))
        local=(p[:,0]>-60)&(p[:,0]<-53)&(p[:,1]>121)&(p[:,1]<129)&(p[:,2]-floor>-.15)&(p[:,2]-floor<3.)
        for row in range(2):
            show=local&~old_roi
            if row:show&=~selected
            for ax,(a,b) in zip(axes[row],[(0,1),(0,2),(1,2)]):
                for blue,color in [(False,'red'),(True,'blue')]:
                    q=show&((rgb==255)==blue)
                    ax.scatter(p[q,a],p[q,b],s=.8,c=color,alpha=.7)
                if row==0:
                    ax.scatter(p[selected,a],p[selected,b],s=1.5,c='orange',label='Confirmed vehicle remnant')
                    ax.legend(fontsize=7)
                ax.set_xlabel('Map '+'XYZ'[a]);ax.set_ylabel('Map '+'XYZ'[b]);ax.grid(alpha=.2)
                ax.set_title('Before' if row==0 else 'After: trees and curb retained')
                if b==1:ax.set_aspect('equal')
        began=time.monotonic();fig.tight_layout();fig.savefig(out/'vehicle_before_after.png',dpi=150);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        assert initial==stamps()
        report=dict(status='completed_confirmed_vehicle_remnant_cleanup',parameters=config,selection=evidence,
                    previous_points=len(old),additional_removed_red=len(chosen),output_points=len(new),
                    retained_blue=int((labels==2).sum()),all_retained_xyzrgb_bitwise_equal_to_previous=True,
                    changed_points_outside_vehicle_component=0,blue_points_deleted=0,
                    inferred_layer_unchanged=True,historical_inputs_unchanged=True,verification=verification,
                    peak_rss_gib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/(1024**2),elapsed_seconds=time.monotonic()-started,
                    completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    limits=['Only this original vehicle component is filtered, including its edge just outside previous blue support.',
                            'Points no more than 0.25m above road remain to protect curb and ambiguous near-ground returns.',
                            'No new road points, segmentation changes or edits to inferred road layer.'])
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (out/'input_stamps.json').write_text(json.dumps(initial,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
