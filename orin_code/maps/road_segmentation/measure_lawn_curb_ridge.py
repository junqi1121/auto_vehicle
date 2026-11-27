#!/usr/bin/env python3
"""Measure near-road curb ridges before the lower planted bed."""
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from scipy.spatial import cKDTree
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  D=ROOT/'outputs_lawn_boundary';d=np.load(D/'roi.npz');p=d['points'][:,:3]
  low=(d['residual']>-.35)&(d['residual']<.7)
  surf=p[low&~d['is_corner']];cor=p[low&d['is_corner']]
  st=cKDTree(surf[:,:2]);ct=cKDTree(cor[:,:2])
  xs=np.arange(-36,33,2.)
  ys=np.arange(1,8.01,.1)
  rows=[]
  for x in xs:
   ts=time.monotonic();q=surf[st.query_ball_point([x,2],8)]
   q=q[abs(q[:,0]-x)<.7]
   road=q[(q[:,1]>-1.5)&(q[:,1]<1.2)]
   X=np.c_[road[:,0]-x,road[:,1],np.ones(len(road))]
   fit=np.linalg.lstsq(X,road[:,2],rcond=None)[0]
   for _ in range(3):
    ok=abs(road[:,2]-X.dot(fit))<.06
    fit=np.linalg.lstsq(X[ok],road[ok,2],rcond=None)[0]
   resid=q[:,2]-np.c_[q[:,0]-x,q[:,1],np.ones(len(q))].dot(fit)
   c=cor[ct.query_ball_point([x,4.5],5)]
   c=c[abs(c[:,0]-x)<.7]
   cr=c[:,2]-np.c_[c[:,0]-x,c[:,1],np.ones(len(c))].dot(fit)
   vals=[]
   for y in ys:
    a=resid[abs(q[:,1]-y)<.08]
    vals.append([float(np.quantile(a,f)) if len(a)>2 else None for f in [.2,.5,.8]])
   rows.append(dict(x=float(x),y=ys.tolist(),residual_quantiles=vals,road_plane=fit.tolist(),corner_y=c[:,1].tolist(),corner_residual=cr.tolist()))
   guard.checkpoint(time.monotonic()-ts)
  (D/'ridge_profiles.json').write_text(json.dumps(rows))
  fig,axes=plt.subplots(6,6,figsize=(21,18))
  for ax,r in zip(axes.ravel(),rows):
   a=np.array(r['residual_quantiles'],float)
   ax.plot(ys,a[:,1],c='black',lw=.8);ax.fill_between(ys,a[:,0],a[:,2],color='silver',alpha=.5)
   ax.scatter(r['corner_y'],r['corner_residual'],c='green',marker='x',s=7,alpha=.5)
   ax.axhline(0,c='blue',lw=.5);ax.axhline(.05,c='gray',ls=':',lw=.5)
   ax.set_xlim(1,8);ax.set_ylim(-.15,.25);ax.set_title('X = %.1f'%r['x']);ax.grid(alpha=.2)
  fig.tight_layout();fig.savefig(D/'lawn_ridge_profiles.png',dpi=130);plt.close(fig)
  # Direct local residual plan view for boundary interpretation only.
  fig,ax=plt.subplots(figsize=(16,6));take=np.flatnonzero(low)
  z=d['residual'][take];sc=ax.scatter(p[take,0],p[take,1],c=z,vmin=-.08,vmax=.14,s=.5,cmap='viridis')
  ax.scatter(cor[:,0],cor[:,1],c='black',s=.6,alpha=.5)
  ax.set_xlim(-36,32);ax.set_ylim(-1,16);ax.set_aspect('equal');ax.grid(alpha=.3)
  fig.colorbar(sc,ax=ax);fig.tight_layout();fig.savefig(D/'lawn_curb_closeup.png',dpi=160);plt.close(fig)
  print('ridge evidence complete',flush=True)

if __name__=='__main__':main()
