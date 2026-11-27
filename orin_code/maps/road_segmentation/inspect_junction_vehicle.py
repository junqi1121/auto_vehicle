#!/usr/bin/env python3
"""Inspect the two main-road access mouths without changing map records."""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    out=ROOT/'outputs_vehicle_remnant'
    out.mkdir(exist_ok=True)
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd,xyz_array
        source=read_pcd(ROOT/'outputs_parked_road/full/GlobalMap_XYZRGB.pcd')
        old_remove=np.load(ROOT/'outputs_road_overhead_clean/removal_mask.npy',mmap_mode='r')
        scopes={'west':[-154,-118,90,160],'east':[-72,-35,90,160]}
        points={k:[] for k in scopes};indices={k:[] for k in scopes};colors={k:[] for k in scopes}
        for start in range(0,len(source),100000):
            began=time.monotonic();q=xyz_array(source[start:start+100000])
            for name,b in scopes.items():
                take=(q[:,0]>=b[0])&(q[:,0]<=b[1])&(q[:,1]>=b[2])&(q[:,1]<=b[3])
                points[name].append(q[take]);indices[name].append(np.flatnonzero(take)+start)
                colors[name].append(source['rgb'][start:start+len(q)].view('<u4')[take])
            guard.checkpoint(time.monotonic()-began)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(1,4,figsize=(16,13))
        for col,name in enumerate(scopes):
            p=np.concatenate(points[name]);ids=np.concatenate(indices[name]);rgb=np.concatenate(colors[name]);removed=old_remove[ids]
            blue=p[rgb==255];tree=cKDTree(blue[:,:2]);floor=np.empty(len(p))
            for start in range(0,len(p),20000):
                began=time.monotonic();q=p[start:start+20000]
                _,j=tree.query(q[:,:2],k=8);floor[start:start+len(q)]=np.median(blue[j,2],axis=1)
                guard.checkpoint(time.monotonic()-began)
            h=p[:,2]-floor
            np.savez(out/(name+'_roi.npz'),points=p,source_indices=ids,rgb=rgb,previous_removed=removed,road_z=floor,height=h)
            for ax,limits,title in [(axes[col*2],(-.15,2.6),'Low surfaces + vehicle height'),(axes[col*2+1],(.3,2.6),'Remaining elevated red')]:
                show=(h>=limits[0])&(h<=limits[1])&~removed
                b=show&(rgb==255);red=show&(rgb==0xff0000)
                ax.scatter(p[b,0],p[b,1],s=.3,c='blue')
                ax.scatter(p[red,0],p[red,1],s=.3,c='red')
                ax.set_title(name+': '+title,fontsize=9);ax.set_aspect('equal');ax.grid(alpha=.2)
                ax.set_xlabel('Map X');ax.set_ylabel('Map Y')
            print(name,len(p),int((~removed).sum()),flush=True)
        fig.tight_layout();fig.savefig(out/'junction_candidates.png',dpi=155);plt.close(fig)


if __name__=='__main__':main()
