#!/usr/bin/env python3
"""Review unsupported 3D islands, protecting connected trees and surfaces."""
from workspace_runtime import activate
ROOT=activate()
import json
import logging
import time
from resource_guard import ResourceGuard


def main():
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    out=ROOT/'outputs_floating_noise'
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        from scipy.spatial import cKDTree
        with np.load(out/'roi.npz') as a:
            p=a['points'];ids=a['source_indices'];rgb=a['rgb']
        coeff=np.array(json.loads((out/'roi_report.json').read_text())['diagnostic_ground_plane'])
        h=p[:,2]-p[:,:2].dot(coeff[:2])-coeff[2]
        started=time.monotonic()
        vox=np.floor(p/.4).astype(np.int32)
        origin=vox.min(axis=0)-2;v=vox-origin;shape=v.max(axis=0)+3
        stride=np.array([int(shape[1])*int(shape[2]),int(shape[2]),1],dtype=np.int64)
        keys=v.dot(stride)
        unique,inv=np.unique(keys,return_inverse=True)
        guard.checkpoint(time.monotonic()-started)
        rows=[];cols=[]
        for dx in [-1,0,1]:
            for dy in [-1,0,1]:
                for dz in [-1,0,1]:
                    offset=int(np.array([dx,dy,dz]).dot(stride))
                    if offset<=0:continue
                    started=time.monotonic()
                    wanted=unique+offset;j=np.searchsorted(unique,wanted)
                    ok=j<len(unique);ok[ok]&=unique[j[ok]]==wanted[ok]
                    rows.append(np.flatnonzero(ok));cols.append(j[ok])
                    guard.checkpoint(time.monotonic()-started)
        started=time.monotonic()
        row=np.concatenate(rows);col=np.concatenate(cols)
        graph=coo_matrix((np.ones(len(row),np.uint8),(row,col)),shape=(len(unique),len(unique))).tocsr()
        n,vlab=connected_components(graph,directed=False)
        lab=vlab[inv]
        counts=np.bincount(lab,minlength=n)
        mn=np.full((n,3),np.inf);mx=np.full((n,3),-np.inf)
        for k in range(3):np.minimum.at(mn[:,k],lab,p[:,k]);np.maximum.at(mx[:,k],lab,p[:,k])
        hmin=np.full(n,np.inf);hmax=np.full(n,-np.inf)
        np.minimum.at(hmin,lab,h);np.maximum.at(hmax,lab,h)
        rooted=hmin<=1.7
        root_vox=np.flatnonzero(rooted[vlab])
        # Use actual representative returns, not voxel centers, for support distance.
        _,first=np.unique(inv,return_index=True)
        root_tree=cKDTree(p[first[root_vox]])
        mindist=np.full(n,np.inf)
        candidate=(~rooted[lab])&(h>1.7)
        all_ids=np.flatnonzero(candidate)
        for start in range(0,len(all_ids),20000):
            began=time.monotonic();take=all_ids[start:start+20000]
            distance,_=root_tree.query(p[take],k=1)
            np.minimum.at(mindist,lab[take],distance)
            guard.checkpoint(time.monotonic()-began)
        # Limit diagnosis to the north side of the reported main road.
        in_review=(mn[:,0]>=-170)&(mx[:,0]<=-25)&(mn[:,1]>=165)&(mx[:,1]<=275)
        selectable=(~rooted)&in_review&(hmin>2.)&(mindist>1.)
        records=[]
        for c in np.flatnonzero((~rooted)&in_review):
            records.append(dict(component=int(c),points=int(counts[c]),minimum_xyz=mn[c].tolist(),maximum_xyz=mx[c].tolist(),
                                minimum_height=float(hmin[c]),maximum_height=float(hmax[c]),
                                nearest_supported_distance=float(mindist[c]),candidate=bool(selectable[c])))
        records.sort(key=lambda q:q['points'],reverse=True)
        report=dict(voxel_size_m=.4,voxel_connectivity=26,root_height_max_m=1.7,
                    review_bounds_xy=[[-170,-25],[165,275]],component_count=n,voxel_count=len(unique),
                    unrooted_components_in_scope=len(records),candidate_components=int(selectable.sum()),
                    candidate_points=int(counts[selectable].sum()),components=records)
        (out/'components.json').write_text(json.dumps(report,indent=2))
        np.savez(out/'components.npz',component=lab,rooted=rooted,candidate_components=selectable,
                 nearest_supported_distance=mindist,minimum_height=hmin,maximum_height=hmax)
        print(json.dumps({k:v for k,v in report.items() if k!='components'}),flush=True)
        print(json.dumps(records[:25],indent=2),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        sample=np.arange(0,len(p),max(1,len(p)//300000));selected=selectable[lab]
        fig,axes=plt.subplots(1,2,figsize=(14,10))
        axes[0].scatter(p[sample,0],p[sample,1],s=.1,c='silver')
        axes[1].scatter(p[sample,1],h[sample],s=.1,c='silver')
        for ax,a,b in [(axes[0],p[:,0],p[:,1]),(axes[1],p[:,1],h)]:
            ax.scatter(a[selected],b[selected],s=1,c='magenta')
        for item in records[:18]:
            if not item['candidate']:continue
            c=item['component'];center=(mn[c]+mx[c])/2
            axes[0].text(center[0],center[1],str(c),fontsize=7)
            axes[1].text(center[1],(hmin[c]+hmax[c])/2,str(c),fontsize=7)
        axes[0].set_aspect('equal');axes[0].set_xlabel('Map X');axes[0].set_ylabel('Map Y')
        axes[1].set_xlabel('Map Y');axes[1].set_ylabel('Height above road [m]');axes[1].grid(alpha=.2)
        fig.tight_layout();fig.savefig(out/'unsupported_components.png',dpi=150);plt.close(fig)


if __name__=='__main__':main()
