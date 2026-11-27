#!/usr/bin/env python3
"""Independent review of detached-component candidates; no deletion authority."""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        out=ROOT/'outputs_floating_noise'
        with np.load(out/'roi.npz') as a:
            p=a['points']; rgb=a['rgb']
        with np.load(out/'components.npz') as a:
            lab=a['component']; rooted=a['rooted']; chosen=a['candidate_components']
        records=json.loads((out/'components.json').read_text())['components']
        coeff=np.array(json.loads((out/'roi_report.json').read_text())['diagnostic_ground_plane'])
        h=p[:,2]-p[:,:2].dot(coeff[:2])-coeff[2]
        began=time.monotonic()
        tree=cKDTree(p[rooted[lab]])
        guard.checkpoint(time.monotonic()-began)
        exact={}
        for row in records:
            if not row['candidate']: continue
            began=time.monotonic(); c=row['component']; q=p[lab==c]
            d,_=tree.query(q)
            exact[c]=float(d.min())
            guard.checkpoint(time.monotonic()-began)
        changed=[{'component':c,'exact_nearest_rooted_distance':d} for c,d in exact.items() if d<=1.]
        result=dict(candidate_components_reviewed=len(exact),
                    components_failing_exact_1m_gate=changed,
                    exact_minimum_support_distance_by_component=exact)
        (out/'independent_component_distances.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({k:v for k,v in result.items() if k!='exact_minimum_support_distance_by_component'}),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        targets=[959,889,459,1523,1650,320]
        fig,axes=plt.subplots(len(targets),3,figsize=(16,25))
        for row,c in enumerate(targets):
            began=time.monotonic()
            q=p[lab==c]; mn=q.min(axis=0); mx=q.max(axis=0)
            local=(p[:,0]>=mn[0]-5)&(p[:,0]<=mx[0]+5)&(p[:,1]>=mn[1]-5)&(p[:,1]<=mx[1]+5)
            use=np.flatnonzero(local)
            use=use[::max(1,len(use)//65000)]
            for ax,(a,b) in zip(axes[row],[(0,1),(0,2),(1,2)]):
                root=use[rooted[lab[use]]]
                other=use[~rooted[lab[use]]]
                ax.scatter(p[root,a],p[root,b],s=.4,c='gray',alpha=.6,rasterized=True)
                ax.scatter(p[other,a],p[other,b],s=.5,c='orange',alpha=.6,rasterized=True)
                ax.scatter(q[:,a],q[:,b],s=2,c='magenta',rasterized=True)
                ax.set_xlabel('XYZ'[a]); ax.set_ylabel('XYZ'[b]); ax.grid(alpha=.2)
                if b==2: ax.set_ylim(-4,max(mx[2]+3,12))
                else: ax.set_aspect('equal')
                ax.set_title('Component %d, n=%d, exact gap %.2fm'%(c,len(q),exact[c]))
            guard.checkpoint(time.monotonic()-began)
        began=time.monotonic();fig.tight_layout();fig.savefig(out/'independent_component_closeups.png',dpi=130);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)


if __name__=='__main__':main()
