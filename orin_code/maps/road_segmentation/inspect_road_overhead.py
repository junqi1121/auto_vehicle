#!/usr/bin/env python3
"""Inspect only current red points vertically above accepted main-road XY."""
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
        with np.load(out/'roi.npz') as a:p=a['points'];ids=a['source_indices'];rgb=a['rgb']
        footprint=np.load(ROOT/'outputs_road_height_clean/road_footprint_mask.npy',mmap_mode='r')[ids]
        scope=(p[:,0]>=-153)&(p[:,0]<=-35)&(p[:,1]>=137)&(p[:,1]<=167)
        footprint &= scope
        coarse=np.load(out/'coarse_components.npz');lab=coarse['component'];protected=coarse['protected'][lab]
        blue=p[rgb==255];tree=cKDTree(blue[:,:2])
        road_z=np.full(len(p),np.nan)
        take=np.flatnonzero(footprint)
        for start in range(0,len(take),20000):
            began=time.monotonic();q=take[start:start+20000]
            _,j=tree.query(p[q,:2],k=8);road_z[q]=np.median(blue[j,2],axis=1)
            guard.checkpoint(time.monotonic()-began)
        overhead=footprint&(rgb==0xff0000)&(p[:,2]-road_z>1.7)
        candidate=overhead&~protected
        unique,count=np.unique(lab[overhead],return_counts=True)
        components=[]
        for c,n in zip(unique,count):
            q=(lab==c)&overhead
            components.append(dict(component=int(c),over_road_points=int(n),whole_component_points=int(coarse['count'][c]),
                                   protected=bool(coarse['protected'][c]),
                                   minimum_xyz=p[q].min(axis=0).tolist(),maximum_xyz=p[q].max(axis=0).tolist(),
                                   delta_z_range=[float((p[q,2]-road_z[q]).min()),float((p[q,2]-road_z[q]).max())]))
        components.sort(key=lambda c:c['over_road_points'],reverse=True)
        report=dict(scope_xy=[[-153,-35],[137,167]],source_road_footprint='outputs_road_height_clean/road_footprint_mask.npy',
                    above_road_red_points=int(overhead.sum()),protected_tree_connected_points=int((overhead&protected).sum()),
                    unsupported_over_road_points=int(candidate.sum()),components=components)
        (out/'road_overhead_report.json').write_text(json.dumps(report,indent=2))
        np.savez(out/'road_overhead_evidence.npz',footprint=footprint,road_z=road_z,overhead=overhead,candidate=candidate)
        print(json.dumps(report,indent=2),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,1,figsize=(15,10))
        b=p[(rgb==255)&scope]
        axes[0].scatter(b[:,0],b[:,1],s=.2,c='blue')
        axes[1].scatter(b[:,0],b[:,2],s=.2,c='blue')
        for q,col,title in [(overhead&protected,'red','Connected to trees/ground'),(candidate,'magenta','Unsupported over road')]:
            axes[0].scatter(p[q,0],p[q,1],s=2,c=col,label=title)
            axes[1].scatter(p[q,0],p[q,2],s=2,c=col,label=title)
        axes[0].set_aspect('equal');axes[0].set_ylabel('Map Y');axes[0].legend(fontsize=9)
        axes[1].set_ylabel('Map Z');axes[1].legend(fontsize=9)
        for ax in axes:ax.set_xlabel('Map X');ax.grid(alpha=.15)
        fig.tight_layout();fig.savefig(out/'road_overhead_candidates.png',dpi=150);plt.close(fig)


if __name__=='__main__':main()
