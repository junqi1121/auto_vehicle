#!/usr/bin/env python3
"""Review low, unsupported road-only stripe while protecting all tree crowns."""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    out=ROOT/'outputs_floating_noise'
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from floating_noise_filter import select_road_floating_strip
        with np.load(out/'roi.npz') as a:p=a['points'];ids=a['source_indices'];rgb=a['rgb']
        with np.load(out/'road_overhead_evidence.npz') as a:footprint=a['footprint'];floor=a['road_z']
        with np.load(out/'coarse_components.npz') as a:
            lab=a['component'];lo=a['minimum_xyz'];hi=a['maximum_xyz'];hmin=a['minimum_height']
        # Require actual near-ground reach, not proximity to the old +1.7m
        # deletion cutoff. Finite-extraction boundary components are protected.
        rooted=(hmin<=.65)|(lo[:,0]<-179)|(hi[:,0]>19)|(lo[:,1]<126)|(hi[:,1]>284)
        connected=rooted[lab]
        coeff=np.array(json.loads((out/'roi_report.json').read_text())['diagnostic_ground_plane'])
        diagnostic_dz=p[:,2]-p[:,:2].dot(coeff[:2])-coeff[2]
        ground_red=(rgb==0xff0000)&connected
        # Every high red return is protected, including unconnected fragments
        # that might be leaves. Expand its XY projection by 1.5m for low points.
        canopy=(rgb==0xff0000)&(diagnostic_dz>=2.5)
        structure_tree=cKDTree(p[ground_red]);canopy_tree=cKDTree(p[canopy,:2])
        dz=p[:,2]-floor
        possible=footprint&(rgb==0xff0000)&(dz>1.7)&(dz<=2.2)&~connected
        structure_distance=np.full(len(p),np.nan);canopy_distance=np.full(len(p),np.nan)
        possible_ids=np.flatnonzero(possible)
        for start in range(0,len(possible_ids),10000):
            began=time.monotonic();q=possible_ids[start:start+10000]
            structure_distance[q]=structure_tree.query(p[q],k=1)[0]
            canopy_distance[q]=canopy_tree.query(p[q,:2],k=1)[0]
            guard.checkpoint(time.monotonic()-began)
        remove=select_road_floating_strip(rgb,footprint,dz,connected,structure_distance,canopy_distance)
        params=dict(scope_xy=[[-153.,-35.],[137.,167.]],minimum_height_m=1.7,maximum_height_m=2.2,
                    near_ground_connection_height_m=.65,connectivity_voxel_m=.8,
                    minimum_grounded_red_distance_m=2.,canopy_projection_clearance_m=1.5,
                    protected_high_return_height_m=2.5,
                    road_footprint='outputs_road_height_clean/road_footprint_mask.npy',
                    instruction='Only above accepted ROAD; no outside-road deletion; protect trees and tree-height returns.')
        (ROOT/'road_floating_noise_constraint.json').write_text(json.dumps(params,ensure_ascii=False,indent=2)+'\n')
        report=dict(parameters=params,road_overhead_red=int((footprint&(rgb==0xff0000)&(dz>1.7)).sum()),
                    low_unconnected_candidates=int(possible.sum()),
                    canopy_buffer_protected=int((possible&(canopy_distance<=1.5)).sum()),
                    grounded_red_buffer_protected=int((possible&(structure_distance<=2.)).sum()),
                    selected_red_points=int(remove.sum()),selected_coarse_components=np.unique(lab[remove]).tolist(),
                    selected_height_range_m=[float(dz[remove].min()),float(dz[remove].max())] if remove.any() else [],
                    minimum_structure_distance_m=float(structure_distance[remove].min()) if remove.any() else None,
                    minimum_canopy_xy_distance_m=float(canopy_distance[remove].min()) if remove.any() else None,
                    removed_outside_road=0,removed_blue=0,removed_at_tree_height=0,
                    earlier_offroad_analysis_applied=False)
        (out/'road_only_selection_report.json').write_text(json.dumps(report,indent=2)+'\n')
        np.savez(out/'road_only_decisions.npz',source_indices=ids,remove=remove,footprint=footprint,road_z=floor,
                 ground_connected=connected,grounded_red_distance=structure_distance,
                 canopy_xy_distance=canopy_distance,component=lab)
        print(json.dumps(report,indent=2),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,2,figsize=(16,8))
        # All original tree-height returns stay visible in the review.
        view=(p[:,0]>=-153)&(p[:,0]<=-35)&(p[:,1]>137)&(p[:,1]<170)
        sample=np.flatnonzero(view);sample=sample[::max(1,len(sample)//170000)]
        for col in range(2):
            use=sample if col==0 else sample[~remove[sample]]
            for blue,color in [(False,'red'),(True,'blue')]:
                q=use[(rgb[use]==255)==blue]
                axes[0,col].scatter(p[q,0],p[q,1],s=.12,c=color,alpha=.7)
            axes[0,col].set_title('Before: all heights' if col==0 else 'After: trees and outside-road unchanged')
            axes[0,col].set_aspect('equal');axes[0,col].set_ylabel('Map Y')
            low=footprint&(p[:,2]-floor<=2.5)
            if col==1:low&=~remove
            for blue,color in [(False,'red'),(True,'blue')]:
                q=low&((rgb==255)==blue)
                axes[1,col].scatter(p[q,0],p[q,2]-floor[q],s=.6,c=color,alpha=.7)
            if col==0:
                axes[1,col].scatter(p[remove,0],dz[remove],s=8,facecolors='none',edgecolors='green',label='Reviewed removal')
                axes[1,col].legend(fontsize=8)
            axes[1,col].set_ylim(-.2,2.5);axes[1,col].set_ylabel('Height above blue road [m]')
        for ax in axes.ravel():ax.set_xlabel('Map X');ax.grid(alpha=.15)
        fig.tight_layout();fig.savefig(out/'road_only_before_after.png',dpi=150);plt.close(fig)


if __name__=='__main__':main()
