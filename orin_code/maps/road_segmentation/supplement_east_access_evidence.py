#!/usr/bin/env python3
"""Inspect softened local curb transition; does not alter accepted geometry."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder=ROOT/'outputs_east_access'
        d=np.load(folder/'roi.npz'); allp=d['points'][:,:3]
        take=(allp[:,0]>-61)&(allp[:,0]<-54)&(allp[:,1]>134.5)&(allp[:,1]<139.5)
        ids=np.flatnonzero(take); p=allp[ids]; corner=d['is_corner'][ids]
        with np.load(folder/'local_surface_labels.npz') as local: after=local['after'][ids]
        low=(p[:,2]>-.3)&(p[:,2]<.6)
        curves=json.loads((folder/'reviewed_access_curbs.json').read_text())
        link=curves['traces']['southwest_return']['unknown_connections'][0]
        a=np.array(link['start_xy']);b=np.array(link['end_xy']); tangent=(b-a)/np.linalg.norm(b-a)
        normal=np.array([tangent[1],-tangent[0]])
        fig,axes=plt.subplots(2,3,figsize=(16,9));records=[]
        for ax,fraction in zip(axes.ravel(),np.linspace(0,1,6)):
            began=time.monotonic();q=a+fraction*(b-a)
            delta=p[:,:2]-q;t=delta.dot(tangent);v=delta.dot(normal)
            raw=(abs(t)<.28)&(abs(v)<2.5)&low
            s=raw&~corner;c=raw&corner
            # Road-side samples exclude the ambiguous transition itself.
            sel=(abs(t)<.45)&(v> -1.25)&(v<-.25)&low&~corner
            X=np.column_stack([t[sel],v[sel],np.ones(sel.sum())]);zz=p[sel,2]
            keep=np.ones(len(zz),bool)
            for _ in range(4):
                coeff=np.linalg.lstsq(X[keep],zz[keep],rcond=None)[0]
                e=zz-X.dot(coeff);keep=abs(e)<.05
            pred=coeff[0]*t+coeff[1]*v+coeff[2]
            outside=raw&(v>.25)&(v<2.5)&(after==2)
            rz=p[outside,2]-pred[outside]
            rec=dict(probe_xy=q.tolist(),probe_basis='unknown chord only, not verified curb',
                     road_plane_coeff_t_v_const=coeff.tolist(),road_surface_support=int(keep.sum()),
                     road_surface_mad_m=float(np.median(abs(e[keep]))*1.4826),
                     remaining_blue_platform_points=int(outside.sum()),
                     remaining_blue_height_above_road_plane_quantiles_m=np.quantile(rz,[.1,.5,.9]).tolist() if len(rz) else [],
                     corner_points=int(c.sum()))
            records.append(rec)
            ax.scatter(v[s],p[s,2],c=np.where(after[s]==2,'blue','red'),s=7,alpha=.5)
            ax.scatter(v[c],p[c,2],c='green',s=12,marker='x')
            vs=np.linspace(-1.5,2.5,100);ax.plot(vs,coeff[1]*vs+coeff[2],c='black',ls='--',label='Road-side plane extension')
            ax.axvline(0,c='orange',ls=':',label='Unverified chord location')
            ax.set_xlim(-1.5,2.5);ax.set_ylim(-.18,.35);ax.grid(alpha=.2)
            ax.set_title('(%.2f, %.2f): %d retained blue outside'%(q[0],q[1],outside.sum()))
            ax.set_xlabel('Normal offset (+ platform side) [m]');ax.set_ylabel('Raw map Z [m]')
            if fraction==0:ax.legend(fontsize=7)
            guard.checkpoint(time.monotonic()-began)
        fig.tight_layout();fig.savefig(folder/'supplemental_evidence.png',dpi=140);plt.close(fig)
        result=dict(scope='SW unknown short curved transition only; no map or accepted config mutations',
                    connection=link,probes=records,
                    finding='Several remaining old-blue samples lie on the raised/ramped platform outside the road search envelope. The transition is softened and curved; two-sided planar step continuity remains unverified.',
                    recommended_label='unknown/red for the finite narrow outside envelope; do not claim a newly confirmed curb or nonroad ground truth')
        (folder/'supplemental_evidence.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(records,indent=2),flush=True)


if __name__=='__main__':main()
