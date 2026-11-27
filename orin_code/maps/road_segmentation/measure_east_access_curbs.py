#!/usr/bin/env python3
"""Measure local two-sided curb steps along scene search guides.

Guides define search windows only. Accepted candidates need separate planar
SurfMap supports and CornerMap evidence; labels are never used for acceptance.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import time
import sys
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder = ROOT / 'outputs_east_access'
        d = np.load(folder / 'roi.npz')
        raw = d['points'][:, :3]
        # Broad local ground search envelope, not a road/nonroad decision.
        low = (d['residual'] > -.8) & (d['residual'] < 1.2)
        p = raw[low & ~d['is_corner']]
        c = raw[low & d['is_corner']]
        tree = cKDTree(p[:, :2]); ctree = cKDTree(c[:, :2])

        def fit(q):
            if len(q) < 9: return None
            ij = np.floor(q[:, :2]/.15).astype(int)
            keys = ij[:, 0]+1000*ij[:, 1]
            a = np.asarray([np.median(q[keys == key], axis=0) for key in np.unique(keys)])
            if len(a) < 6: return None
            X = np.column_stack([a[:, :2], np.ones(len(a))])
            good = np.ones(len(a), bool)
            for _ in range(4):
                if good.sum() < 6: return None
                coeff = np.linalg.lstsq(X[good], a[good, 2], rcond=None)[0]
                err = a[:, 2]-X.dot(coeff)
                good = abs(err) < .055
            rough = float(np.median(abs(err[good]))*1.4826)
            if rough > .035 or max(abs(coeff[:2])) > .20: return None
            return dict(coeff=coeff.tolist(), roughness_m=rough,
                        cells=int(good.sum()), raw_points=len(q))

        # Each guide is oriented so its right normal points toward the raised
        # platform, and its left side is the actual carriageway.
        guides = {
            'southwest_return': [[-78,142.65],[-72,141.9],[-66,141.05],[-62,140.45],
                                 [-60,139.95],[-58.8,139.2],[-57.9,138.0],[-57.4,136.3],
                                 [-57.4,134],[-57.6,132],[-58,129],[-58.35,126],[-58.7,122]],
            'southeast_return': [[-51.4,122],[-51.2,126],[-51.0,130],[-50.8,132],
                                 [-50.5,134],[-50.1,136],[-49.4,137.3],[-47.8,138.3],
                                 [-44,138.5],[-40,138],[-35,137.3]],
            'north': [[-35,156.2],[-45,156.9],[-55,157.6],[-65,158.4],[-75,159.1],[-85,159.8]],
        }
        destination = folder/'measured_curb_candidates.json'
        result = json.loads(destination.read_text()) if destination.exists() else {}
        for name, guide in guides.items():
            if len(sys.argv)>1 and name not in sys.argv[1:]: continue
            anchors = np.asarray(guide, float)
            arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(anchors, axis=0), axis=1))]
            out = []
            for s in np.arange(0, arc[-1]+.001, .6):
                began = time.monotonic()
                q = np.array([np.interp(s,arc,anchors[:,j]) for j in range(2)])
                before=max(0,s-.6); after=min(arc[-1],s+.6)
                tangent=np.array([np.interp(after,arc,anchors[:,j])-np.interp(before,arc,anchors[:,j]) for j in range(2)])
                tangent/=np.linalg.norm(tangent)
                normal=np.array([tangent[1],-tangent[0]])
                nearby=p[tree.query_ball_point(q,2.5)]
                corners=c[ctree.query_ball_point(q,2)]
                vals=[]
                for shift in np.arange(-1.2,1.201,.08):
                    center=q+shift*normal
                    delta=nearby[:,:2]-center
                    t=delta.dot(tangent); v=delta.dot(normal)
                    lo=(abs(t)<.55)&(v>-.85)&(v<-.18)
                    hi=(abs(t)<.55)&(v>.18)&(v<.85)
                    lower=fit(np.column_stack([t[lo],v[lo],nearby[lo,2]]))
                    higher=fit(np.column_stack([t[hi],v[hi],nearby[hi,2]]))
                    if lower is None or higher is None:continue
                    step=higher['coeff'][2]-lower['coeff'][2]
                    if not .045<step<.30:continue
                    cd=corners[:,:2]-center; ct=cd.dot(tangent); cv=cd.dot(normal)
                    ch=corners[:,2]-(lower['coeff'][0]*ct+lower['coeff'][1]*cv+lower['coeff'][2])
                    cn=int(np.count_nonzero((abs(ct)<.65)&(abs(cv)<.2)&(ch>.015)&(ch<step+.10)))
                    if cn<2:continue
                    score=min(step,.17)-2*(lower['roughness_m']+higher['roughness_m'])+.006*min(cn,6)-.015*abs(shift)
                    vals.append(dict(xy=center.tolist(),shift=float(shift),step_m=float(step),
                                     lower=lower,higher=higher,corner_points=cn,score=float(score)))
                vals.sort(key=lambda v:v['score'],reverse=True)
                out.append(dict(s=float(s),guide_xy=q.tolist(),normal=normal.tolist(),tangent=tangent.tolist(),candidates=vals))
                if vals: print(name,round(s,1),[round(x,2) for x in vals[0]['xy']],round(vals[0]['step_m'],3),vals[0]['corner_points'],flush=True)
                else:print(name,round(s,1),'NONE',flush=True)
                guard.checkpoint(time.monotonic()-began)
            result[name]=out
            (folder/'measured_curb_candidates.json').write_text(json.dumps(result,indent=2))
        fig,ax=plt.subplots(figsize=(14,12))
        take=np.flatnonzero(low)
        ax.scatter(raw[take[::5],0],raw[take[::5],1],s=.3,c='silver')
        ax.scatter(c[:,0],c[:,1],s=.3,c='gray')
        for name,color in zip(result,['green','orange','purple']):
            best=[r['candidates'][0] for r in result[name] if r['candidates']]
            ax.plot([r['xy'][0] for r in best],[r['xy'][1] for r in best],'.-',c=color,label=name)
            for r in best[::5]:ax.text(*r['xy'],'%.0fcm'%(r['step_m']*100),fontsize=7)
        ax.set_xlim(-87,-34);ax.set_ylim(120,165);ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend()
        ax.set_title('Independent raw SurfMap plane / CornerMap step candidates')
        fig.tight_layout();fig.savefig(folder/'measured_access_curbs.png',dpi=140);plt.close(fig)
        print('DONE',flush=True)


if __name__=='__main__':main()
