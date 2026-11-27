#!/usr/bin/env python3
"""Select supported curb candidates and document unknown connections."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json
import time


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder=ROOT/'outputs_east_access'
        all_rows=json.loads((folder/'measured_curb_candidates.json').read_text())
        traces={}
        for name, rows in all_rows.items():
            usable=[]
            for row in rows:
                vals=[c for c in row['candidates'] if c['step_m']>=.06 and
                      (name=='southwest_return' or abs(c['shift'])<=.56)]
                if vals: usable.append((row,vals))
            costs=[]; back=[]
            for i,(row,vals) in enumerate(usable):
                base=-np.array([v['score'] for v in vals])
                if i==0 or row['s']-usable[i-1][0]['s']>3:
                    costs.append(base);back.append(np.full(len(vals),-1,int));continue
                prev=usable[i-1][1]
                delta=abs(np.array([v['shift'] for v in vals])[:,None]-np.array([v['shift'] for v in prev])[None,:])
                joint=costs[-1][None,:]+.14*delta
                ix=np.argmin(joint,axis=1)
                costs.append(base+joint[np.arange(len(vals)),ix]);back.append(ix)
            selected=[None]*len(usable); j=int(np.argmin(costs[-1]))
            for i in range(len(usable)-1,-1,-1):
                row,vals=usable[i]; v=vals[j]
                selected[i]=dict(v,s=row['s'],normal=row['normal'],tangent=row['tangent'])
                j=int(back[i][j]) if i else -1
                if i and j<0:j=int(np.argmin(costs[i-1]))
            # Limit delivery to the requested finite neighborhood; no extrapolation.
            selected=[v for v in selected if -75<v['xy'][0]<-35 and v['xy'][1]>=127.7]
            verified=[]; uncertain=[]
            for i,(a,b) in enumerate(zip(selected[:-1],selected[1:])):
                length=float(np.linalg.norm(np.array(b['xy'])-a['xy']))
                d=np.clip(np.dot(a['tangent'],b['tangent']),-1,1)
                angle=float(np.degrees(np.arccos(d)))
                e=dict(start_xy=a['xy'],end_xy=b['xy'],length_m=length,
                       min_step_m=min(a['step_m'],b['step_m']),
                       tangent_change_deg=angle,source_indices=[i,i+1])
                # Gaps beyond adjacent 0.6m samples are never promoted to measured.
                if b['s']-a['s']<=1.21 and length<=1.4 and angle<=25:
                    verified.append(e)
                else:
                    e['reason']='missing consecutive step support; connection is not a measured curb'
                    uncertain.append(e)
            traces[name]=dict(vertices=selected,verified_segments=verified,unknown_connections=uncertain)
        # Footprint is only an addition search envelope. Every long unsupported
        # connection is shifted toward the road and has NO barrier authority.
        sw=np.asarray([v['xy'] for v in traces['southwest_return']['vertices']])
        se=np.asarray([v['xy'] for v in traces['southeast_return']['vertices']])
        north=np.asarray([v['xy'] for v in traces['north']['vertices']])
        # Constrain the finite longitudinal caps by interpolation, not extrapolation.
        def crop_x(a,lo,hi):
            keep=(a[:,0]>=lo)&(a[:,0]<=hi)
            return a[keep]
        sw=crop_x(sw,-74,-36);sw=sw[sw[:,1]>=128]
        se=crop_x(se,-74,-36);se=se[se[:,1]>=128]
        north=crop_x(north,-74,-36)
        nsearch=[]
        for i,q in enumerate(north):
            q=q.copy()
            near_gap=(i>0 and np.linalg.norm(north[i]-north[i-1])>3) or (i+1<len(north) and np.linalg.norm(north[i+1]-north[i])>3)
            if near_gap:q[1]-=.55
            nsearch.append(q.tolist())
        polygon=sw.tolist()+se.tolist()+nsearch
        result=dict(
            purpose='Measured curbs for the reported east access; road left of each directed curve.',
            source='pcd2 GlobalMap original SurfMap and CornerMap points, extracted ROI',
            reported_pose_xy=[-62.19481758568844,142.42826365730295],
            surface_search_z_range=[-.45,.85],
            scope_polygon=[[-74,128],[-36,128],[-36,161],[-74,161]],
            road_addition_search_polygon=polygon,
            search_polygon_note='Open end caps bound only this local operation. North unsupported connection inset 0.55m toward road; it is NOT verified curb. Recheck 2D surface and retain unknown auxiliary labels near unsupported connections.',
            traces=traces,
            boundary_margin_m=.20,
            caution='Only verified_segments may remove inherited blue on the platform side. Never use long unknown connections as confirmed barriers. South end cap is an open road connection.',
        )
        (folder/'reviewed_access_curbs.json').write_text(json.dumps(result,indent=2))
        d=np.load(folder/'roi.npz');p=d['points'][:,:3]
        ground=(p[:,2]>-.6)&(p[:,2]<1.1)
        fig,ax=plt.subplots(figsize=(13,11))
        si=np.flatnonzero(ground&~d['is_corner']); ci=np.flatnonzero(ground&d['is_corner'])
        ax.scatter(p[si[::4],0],p[si[::4],1],s=.3,c='silver')
        ax.scatter(p[ci,0],p[ci,1],s=.5,c='gray')
        for name,tr in traces.items():
            for e in tr['verified_segments']:
                xy=np.array([e['start_xy'],e['end_xy']]); ax.plot(xy[:,0],xy[:,1],c='green',lw=2)
            for e in tr['unknown_connections']:
                xy=np.array([e['start_xy'],e['end_xy']]); ax.plot(xy[:,0],xy[:,1],'--',c='orange',lw=1.5)
        poly=np.array(polygon+[polygon[0]])
        ax.plot(poly[:,0],poly[:,1],':',color='purple',lw=1,label='Addition search envelope; open caps')
        ax.set_xlim(-75,-35);ax.set_ylim(127,161);ax.set_aspect('equal');ax.grid(alpha=.2)
        ax.set_title('Green: measured curb segments; orange: unknown connections')
        ax.legend();fig.tight_layout();fig.savefig(folder/'reviewed_access_curbs.png',dpi=150);plt.close(fig)
        # Independent raw transverse evidence; no labels influence plane estimation.
        targets=[('southwest_return',[-65,140.5]),('southwest_return',[-59,139]),('southwest_return',[-57,135]),
                 ('southwest_return',[-57.4,129]),('southeast_return',[-50.5,134]),('southeast_return',[-47.5,138]),
                 ('southeast_return',[-40,137]),('north',[-43,156.5]),('north',[-72,159])]
        fig,axes=plt.subplots(3,3,figsize=(15,12))
        for ax,(name,target) in zip(axes.ravel(),targets):
            began=time.monotonic()
            v=min(traces[name]['vertices'],key=lambda q:np.linalg.norm(np.array(q['xy'])-target))
            xy=np.array(v['xy']); normal=np.array(v['normal']);tangent=np.array(v['tangent'])
            delta=p[:,:2]-xy; t=delta.dot(tangent); u=delta.dot(normal)
            keep=(abs(t)<.45)&(abs(u)<1.3)&ground
            s=keep&~d['is_corner'];c=keep&d['is_corner']
            ax.scatter(u[s],p[s,2],c='gray',s=3,alpha=.5)
            ax.scatter(u[c],p[c,2],c='green',s=8,marker='x')
            for side,color,us in [('lower','blue',np.linspace(-1,-.12,30)),('higher','red',np.linspace(.12,1,30))]:
                coef=v[side]['coeff'];ax.plot(us,coef[1]*us+coef[2],c=color,lw=2)
            ax.axvline(0,c='green',lw=1)
            ax.set_ylim(v['lower']['coeff'][2]-.2,v['higher']['coeff'][2]+.25)
            ax.set_title('(%.2f, %.2f), step %.1f cm'%(xy[0],xy[1],100*v['step_m']))
            ax.set_xlabel('Normal offset, + raised platform [m]');ax.set_ylabel('Raw Z [m]');ax.grid(alpha=.2)
            guard.checkpoint(time.monotonic()-began)
        fig.tight_layout();fig.savefig(folder/'measured_access_normal_profiles.png',dpi=140);plt.close(fig)
        print(json.dumps({name:{'nodes':len(tr['vertices']),'verified_segments':len(tr['verified_segments']),'unknown_connections':len(tr['unknown_connections'])}for name,tr in traces.items()},indent=2),flush=True)


if __name__=='__main__':main()
