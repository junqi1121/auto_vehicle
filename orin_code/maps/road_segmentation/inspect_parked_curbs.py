#!/usr/bin/env python3
"""Independently measure curbs beside the parked-car road from raw ROI geometry.

Search windows follow the measured straight road axis. Geometry must supply a
lower inside plane, an outside raised platform and nearby CornerMap returns.
Car body edges farther inside the road cannot become a road boundary.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder = ROOT/'outputs_parked_road'
        d = np.load(folder/'roi.npz')
        print('CACHE_KEYS',d.files,flush=True)
        raw = d['points'][:, :3]
        is_corner = d['is_corner']
        rs = json.loads((ROOT/'outputs_trajectory/sections.json').read_text())['records']
        rs = [r for r in rs if -80 < r['center'][1] < 10 and -151 < r['center'][0] < -139]
        centers = np.asarray([r['center'][:2] for r in rs])
        axis = np.polyfit(centers[:,1], centers[:,0], 1)
        center_z = np.asarray([r['plane'][2] for r in rs])
        centers_order = np.argsort(centers[:,1])
        prediction = np.interp(raw[:,1],centers[centers_order,1],center_z[centers_order])
        residual = raw[:,2]-prediction
        # Only a broad scene search envelope; final selection below uses two
        # independent planes and corner evidence, rather than this threshold.
        ground_envelope = (residual>-.3)&(residual<.65)
        p = raw[ground_envelope & ~is_corner]
        c = raw[ground_envelope & is_corner]
        tree=cKDTree(p[:,:2]); ctree=cKDTree(c[:,:2])
        tangent=np.array([axis[0],1.]); tangent/=np.linalg.norm(tangent)
        right=np.array([tangent[1],-tangent[0]])

        def fit(q):
            if len(q)<15:return None
            ij=np.floor(q[:,:2]/.14).astype(int)
            _, inverse=np.unique(ij,axis=0,return_inverse=True)
            a=np.asarray([np.median(q[inverse==j],axis=0) for j in range(inverse.max()+1)])
            if len(a)<8:return None
            X=np.column_stack([a[:,:2],np.ones(len(a))]); good=np.ones(len(a),bool)
            for iteration in range(4):
                if good.sum()<8:return None
                coef=np.linalg.lstsq(X[good],a[good,2],rcond=None)[0]
                error=a[:,2]-X.dot(coef)
                good=abs(error)<.045
            if good.mean()<.70:return None
            rough=float(np.median(abs(error[good]))*1.4826)
            if rough>.028 or max(abs(coef[:2]))>.17:return None
            return {'coeff':coef.tolist(),'roughness_m':rough,'cells':int(good.sum()),'raw_points':len(q)}

        measurements=[]
        lo=max(-76,float(raw[:,1].min())+2); hi=min(8,float(raw[:,1].max())-2)
        for y in np.arange(np.ceil(lo/2)*2,hi+.01,2):
            began=time.monotonic()
            center=np.array([np.polyval(axis,y),y])
            record={'y':float(y),'trajectory_xy':center.tolist()}
            for side,sign,expected in [('left',-1,1.2),('right',1,4.8)]:
                normal=right*sign
                guide=center+expected*normal
                q=p[tree.query_ball_point(guide,3)]
                corners=c[ctree.query_ball_point(guide,2.5)]
                candidates=[]; plane_candidates=[]
                for shift in np.arange(-.65,.651,.05):
                    edge=guide+shift*normal
                    delta=q[:,:2]-edge; t=delta.dot(tangent); v=delta.dot(normal)
                    low=(abs(t)<.9)&(v>-.95)&(v<-.20)
                    high=(abs(t)<.9)&(v>.20)&(v<.95)
                    lower=fit(np.column_stack([t[low],v[low],q[low,2]]))
                    higher=fit(np.column_stack([t[high],v[high],q[high,2]]))
                    if lower is None or higher is None:continue
                    step=higher['coeff'][2]-lower['coeff'][2]
                    if not .045<step<.27:continue
                    delta=corners[:,:2]-edge; ct=delta.dot(tangent); cv=delta.dot(normal)
                    dz=corners[:,2]-(lower['coeff'][0]*ct+lower['coeff'][1]*cv+lower['coeff'][2])
                    relevant=(abs(ct)<1)&(abs(cv)<.20)&(dz>.01)&(dz<step+.09)
                    count=int(relevant.sum())
                    corner_span=float(np.ptp(ct[relevant])) if count else 0.
                    score=min(step,.17)-2*(lower['roughness_m']+higher['roughness_m'])+.003*min(count,20)-.01*abs(shift)
                    evidence={'xy':edge.tolist(),'offset_m':float(expected+shift),'step_m':float(step),'lower':lower,'higher':higher,'corner_points':count,'corner_longitudinal_span_m':corner_span,'score':float(score)}
                    plane_candidates.append(evidence)
                    if count<2 or corner_span<.55:continue
                    candidates.append(evidence)
                candidates.sort(key=lambda r:r['score'],reverse=True)
                plane_candidates.sort(key=lambda r:r['score'],reverse=True)
                record[side]=candidates[:8]
                record[side+'_two_planes']=plane_candidates[:8]
            measurements.append(record)
            print('Y',y,[(side,record[side][0]['offset_m'],record[side][0]['step_m']) for side in ['left','right'] if record[side]],flush=True)
            guard.checkpoint(time.monotonic()-began)
        result={'method':'Independent low SurfMap planes with CornerMap edge support; disjoint longitudinal 1.8 m windows at 2 m spacing','axis_x_per_y_intercept':axis.tolist(),'measurements':measurements,'boundaries':{}}
        for side in ['left','right']:
            witnesses=[r[side][0] for r in measurements if r[side]]
            if len(witnesses)<3:continue
            xy=np.asarray([r['xy'] for r in witnesses]); good=np.ones(len(xy),bool)
            for iteration in range(4):
                line=np.polyfit(xy[good,1],xy[good,0],1)
                err=xy[:,0]-np.polyval(line,xy[:,1]); good=abs(err)<.18
            result['boundaries'][side]={'line_x_per_y_intercept':line.tolist(),'witness_count':int(good.sum()),'y_observed_range':[float(xy[good,1].min()),float(xy[good,1].max())],'maximum_witness_line_error_m':float(abs(err[good]).max()),'step_median_m':float(np.median([r['step_m'] for r,g in zip(witnesses,good) if g])),'witness_xy':xy[good].tolist()}
        (folder/'measured_parked_curbs.json').write_text(json.dumps(result,indent=2))
        fig,axes=plt.subplots(1,2,figsize=(13,16))
        vis=np.flatnonzero(ground_envelope)
        sc=axes[0].scatter(raw[vis[::3],0],raw[vis[::3],1],c=residual[vis[::3]],s=.6,vmin=-.15,vmax=.4,cmap='viridis')
        fig.colorbar(sc,ax=axes[0],label='Z relative to central road reference (m)')
        ci=np.flatnonzero(ground_envelope&is_corner)
        axes[1].scatter(raw[ci,0],raw[ci,1],s=.8,c='gray')
        for side,color in [('left','limegreen'),('right','orange')]:
            w=[r[side][0] for r in measurements if r[side]]
            for ax in axes:
                ax.scatter([q['xy'][0] for q in w],[q['xy'][1] for q in w],s=14,c=color,label=side+' measured')
                if side in result['boundaries']:
                    b=result['boundaries'][side]; yy=np.asarray(b['y_observed_range']);xx=np.polyval(b['line_x_per_y_intercept'],yy)
                    ax.plot(xx,yy,c=color,lw=2)
        for ax in axes:
            ax.scatter([-145.79166],[-49.99116],s=90,marker='*',edgecolors='black',c='yellow',zorder=5)
            ax.set_xlim(-151,-136);ax.set_ylim(lo,hi);ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(loc='upper right');ax.set_xlabel('Map X (m)');ax.set_ylabel('Map Y (m)')
        axes[0].set_title('Raw low surfaces and independently measured curbs')
        axes[1].set_title('CornerMap support and straight boundary fit')
        fig.tight_layout();fig.savefig(folder/'measured_parked_curbs.png',dpi=150);plt.close(fig)
        print(json.dumps(result['boundaries'],indent=2),flush=True)


if __name__=='__main__':main()
