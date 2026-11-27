#!/usr/bin/env python3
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
        from floating_noise_filter import voxel_components,component_statistics
        with np.load(out/'roi.npz') as a:p=a['points']
        fine=np.load(out/'components.npz')
        coeff=np.array(json.loads((out/'roi_report.json').read_text())['diagnostic_ground_plane'])
        h=p[:,2]-p[:,:2].dot(coeff[:2])-coeff[2]
        lab,n=voxel_components(p,.8,guard)
        st=component_statistics(p,lab,h,guard)
        rooted=st['minimum_height']<=1.7
        # Protect all components that reach the finite extraction boundary.
        lo=st['minimum_xyz'];hi=st['maximum_xyz']
        boundary=(lo[:,0]<-179)|(hi[:,0]>19)|(lo[:,1]<126)|(hi[:,1]>284)
        protect=rooted|boundary
        exact_tree=cKDTree(p[protect[lab]])
        distance=np.full(n,np.inf)
        for start in range(0,len(p),20000):
            began=time.monotonic();q=p[start:start+20000];q_lab=lab[start:start+20000]
            take=~protect[q_lab]
            if take.any():
                dist,_=exact_tree.query(q[take],k=1)
                np.minimum.at(distance,q_lab[take],dist)
            guard.checkpoint(time.monotonic()-began)
        in_scope=(lo[:,0]>=-170)&(hi[:,0]<=-25)&(lo[:,1]>=180)&(hi[:,1]<=275)
        candidate=(~protect)&in_scope&(st['minimum_height']>2.)&(distance>2.)
        report=[]
        for c in np.flatnonzero(candidate):
            take=lab==c
            report.append(dict(component=int(c),points=int(st['count'][c]),minimum_xyz=lo[c].tolist(),maximum_xyz=hi[c].tolist(),
                               minimum_height=float(st['minimum_height'][c]),maximum_height=float(st['maximum_height'][c]),
                               exact_nearest_protected_distance=float(distance[c]),fine_components=np.unique(fine['component'][take]).tolist()))
        report.sort(key=lambda q:q['points'],reverse=True)
        np.savez(out/'coarse_components.npz',component=lab,protected=protect,candidate_components=candidate,
                 exact_nearest_protected_distance=distance,**st)
        doc=dict(voxel_size_m=.8,root_height_max_m=1.7,minimum_separation_m=2.,
                 components_total=n,candidate_points=int(st['count'][candidate].sum()),components=report)
        (out/'coarse_components.json').write_text(json.dumps(doc,indent=2))
        print(json.dumps(doc,indent=2),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        sample=np.arange(0,len(p),max(1,len(p)//300000));sel=candidate[lab]
        fig,axes=plt.subplots(1,2,figsize=(15,9))
        for ax,a,b in [(axes[0],p[:,0],p[:,1]),(axes[1],p[:,1],h)]:
            ax.scatter(a[sample],b[sample],s=.12,c='silver')
            ax.scatter(a[sel],b[sel],s=1,c='magenta')
        for item in report[:15]:
            c=item['component'];mid=(lo[c]+hi[c])/2
            axes[0].text(mid[0],mid[1],str(c),fontsize=8)
            axes[1].text(mid[1],(st['minimum_height'][c]+st['maximum_height'][c])/2,str(c),fontsize=8)
        axes[0].set_aspect('equal');axes[0].set_xlabel('Map X');axes[0].set_ylabel('Map Y')
        axes[1].set_xlabel('Map Y');axes[1].set_ylabel('Height above road [m]')
        fig.tight_layout();fig.savefig(out/'coarse_review_candidates.png',dpi=140);plt.close(fig)


if __name__=='__main__':main()
