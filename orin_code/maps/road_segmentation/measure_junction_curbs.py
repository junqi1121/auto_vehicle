#!/usr/bin/env python3
"""Diagnostic curb traces from raw surface cuts; no map-label mutation."""
from workspace_runtime import activate
ROOT=activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder=ROOT/'outputs_surface_continuity'
        d=np.load(folder/'roi.npz'); p=d['points']; is_corner=d['is_corner']
        surf=p[(~is_corner)&(p[:,2]>.4)&(p[:,2]<2.0),:3]
        corner=p[is_corner&(p[:,2]>.4)&(p[:,2]<2.0),:3]
        ys=np.arange(143.1,171.,.2)
        records=[]
        for x in np.arange(-160.,-109.,1.):
            began=time.monotonic()
            cut=surf[np.abs(surf[:,0]-x)<=.5]
            z=np.full(len(ys),np.nan); counts=np.zeros(len(ys),int)
            for j,y in enumerate(ys):
                zs=np.sort(cut[np.abs(cut[:,1]-y)<.1,2])
                if len(zs)<3: continue
                cnt=np.searchsorted(zs,zs+.08,side='right')-np.arange(len(zs))
                i=int(np.argmax(cnt)); band=zs[i:i+cnt[i]]
                if len(band)<3: continue
                z[j]=np.median(band);counts[j]=len(band)
            for side,sign,lo,hi in [('north',1,162.,169.),('south',-1,146.,152.)]:
                if side=='south' and -141.<x<-131.: continue
                candidates=[]
                for y in np.arange(lo,hi,.1):
                    m0=(ys>y-.85)&(ys<y-.20)&np.isfinite(z)
                    m1=(ys>y+.20)&(ys<y+.85)&np.isfinite(z)
                    if min(m0.sum(),m1.sum())<2:continue
                    a=np.polyfit(ys[m0]-y,z[m0],1)
                    b=np.polyfit(ys[m1]-y,z[m1],1)
                    step=sign*(b[1]-a[1]); rough=max(np.median(np.abs(z[m0]-np.polyval(a,ys[m0]-y))),np.median(np.abs(z[m1]-np.polyval(b,ys[m1]-y))))
                    if not .06<=step<=.30 or rough>.035 or max(abs(a[0]),abs(b[0]))>.30:continue
                    c=corner[(np.abs(corner[:,0]-x)<.6)&(np.abs(corner[:,1]-y)<.20)]
                    nc=len(c)
                    if nc<2:continue
                    below=(ys>y-.35)&(ys<y-.05)&np.isfinite(z)
                    above=(ys>y+.05)&(ys<y+.35)&np.isfinite(z)
                    if not below.any() or not above.any():continue
                    immediate=sign*(np.median(z[above])-np.median(z[below]))
                    if immediate<.04:continue
                    # Prefer split centered on the sharpest local transition,
                    # not far enough away to absorb it into a fitted platform.
                    score=immediate+.15*step-rough+.002*min(nc,10)
                    candidates.append({'x':float(x),'y':float(y),'step_m':float(step),'road_z':float(a[1] if sign==1 else b[1]),'platform_z':float(b[1] if sign==1 else a[1]),'roughness_m':float(rough),'corner_points':nc,'score':float(score),'side':side})
                if candidates:
                    best=max(candidates,key=lambda a:a['score']);records.append(best)
            guard.checkpoint(time.monotonic()-began)
        (folder/'measured_junction_curb_candidates.json').write_text(json.dumps(records,indent=2))
        fig,ax=plt.subplots(figsize=(12,8))
        ax.scatter(surf[::4,0],surf[::4,1],s=.25,c='silver')
        ax.scatter(corner[:,0],corner[:,1],s=.5,c='gray')
        for side,color in [('north','darkgreen'),('south','orange')]:
            r=[a for a in records if a['side']==side]
            ax.plot([a['x'] for a in r],[a['y'] for a in r],'.-',c=color,label=side)
            for a in r[::3]:ax.text(a['x'],a['y']+.2,'%.0f cm'%(a['step_m']*100),fontsize=6)
        ax.set_xlim(-161,-109);ax.set_ylim(143,172);ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend()
        ax.set_title('Raw Surf + Corner verified curb candidates (south entry is deliberately open)')
        fig.tight_layout();fig.savefig(folder/'measured_junction_curb_candidates.png',dpi=150);plt.close(fig)
        print(json.dumps(records,indent=2),flush=True)


if __name__=='__main__':main()
