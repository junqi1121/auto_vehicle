#!/usr/bin/env python3
"""Fit and review the finite measured road before changing the full map."""
from workspace_runtime import activate
ROOT=activate()
import json
import logging
import time
from resource_guard import ResourceGuard


def main():
    out=ROOT/'outputs_parked_road'
    measured=json.loads((out/'measured_parked_curbs.json').read_text())
    config=dict(left_x_from_y=measured['boundaries']['left']['line_x_per_y_intercept'],
                right_x_from_y=measured['boundaries']['right']['line_x_per_y_intercept'],
                y_range=[-53.,-8.], curb_inset_m=.15, ground_tolerance_m=.055,
                inference_grid_m=.20, inference_measured_distance_m=.22,
                inferred_color_rgb=[0,255,255])
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from parked_road_surface import ParkedRoadSurface, measured_ground_candidates, update_local_labels_and_removal
        with np.load(out/'roi.npz') as a:
            p=a['points']; before=a['labels']; old_remove=a['removed_before']; ids=a['source_indices']; corner=a['is_corner']
        surface=ParkedRoadSurface(p,before,corner,config,guard)
        selected,floor,candidates,diags=measured_ground_candidates(p,before,surface,config,guard)
        after,remove,inside=update_local_labels_and_removal(p,before,old_remove,selected,floor,config)
        np.savez(out/'road_model.npz',stations=surface.stations,coefficients=surface.coefficients)
        np.savez(out/'local_decisions.npz',source_indices=ids,before=before,after=after,previous_removed=old_remove,
                 remove=remove,inside=inside,floor=floor,ground_candidates=candidates,candidate_diagnostics=diags)
        (ROOT/'parked_road_constraint.json').write_text(json.dumps(config,indent=2))
        report=dict(config=config,station_fits=surface.diagnostics,added_blue=int(selected.sum()),
                    restored_previously_removed_ground=int((selected&old_remove).sum()),
                    newly_removed_red=int((remove&~old_remove).sum()),
                    within_scope_old_blue=int(((before==2)&inside).sum()),
                    retained_red_above_band=int((inside&(after!=2)&~remove&(p[:,2]-floor>1.7)).sum()),
                    retained_red_below_band=int((inside&(after!=2)&~remove&(p[:,2]-floor < -1.7)).sum()))
        (out/'local_road_report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        began=time.monotonic()
        fig,axes=plt.subplots(1,3,figsize=(12,13))
        view=(p[:,1]>=-55)&(p[:,1]<=-6)&(p[:,0]>-150)&(p[:,0]<-136)&(np.abs(p[:,2]-floor)<2.)
        for ax,labels,deleted,title in zip(axes[:2],[before,after],[old_remove,remove],['Before','Measured ground recovery + cleanup']):
            for blue,color in [(False,'red'),(True,'blue')]:
                take=view&~deleted&((labels==2)==blue)
                ax.scatter(p[take,0],p[take,1],s=.6,c=color,alpha=.65,rasterized=True)
            ax.set_title(title,fontsize=9)
        take=view&selected
        axes[2].scatter(p[view,0],p[view,1],s=.2,c='silver',alpha=.3,rasterized=True)
        axes[2].scatter(p[take,0],p[take,1],s=2,c='blue',label='Recovered measured road')
        take=view&remove&~old_remove
        axes[2].scatter(p[take,0],p[take,1],s=.3,c='orange',label='Additional removed red')
        axes[2].set_title('Local changes');axes[2].legend(fontsize=7)
        for ax in axes:
            for key in ['left_x_from_y','right_x_from_y']:
                y=np.asarray(config['y_range']);ax.plot(np.polyval(config[key],y),y,c='limegreen',lw=1)
            ax.set_xlim(-150,-136);ax.set_ylim(-55,-6);ax.set_aspect('equal');ax.grid(alpha=.15)
            ax.set_xlabel('Map X [m]');ax.set_ylabel('Map Y [m]')
        fig.tight_layout();fig.savefig(out/'measured_road_before_after.png',dpi=145);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        fig,axes=plt.subplots(5,1,figsize=(12,12))
        for ax,y in zip(axes,[-50,-40,-30,-20,-10]):
            began=time.monotonic()
            take=(np.abs(p[:,1]-y)<.7)&(p[:,0]>-149)&(p[:,0]<-137)&(np.abs(p[:,2]-floor)<1.9)
            for blue,color in [(False,'red'),(True,'blue')]:
                q=take&((after==2)==blue)
                ax.scatter(p[q,0],p[q,2],c=color,s=1,alpha=.5,rasterized=True)
            x=np.linspace(np.polyval(config['left_x_from_y'],y),np.polyval(config['right_x_from_y'],y),100)
            ax.plot(x,surface.predict(np.column_stack((x,np.full(len(x),y)))),c='black',lw=1.4)
            ax.set_title('Y=%.1f: raw returns and local road model'%y);ax.grid(alpha=.2)
            ax.set_xlabel('Map X [m]');ax.set_ylabel('Z [m]')
            guard.checkpoint(time.monotonic()-began)
        began=time.monotonic();fig.tight_layout();fig.savefig(out/'road_model_cross_sections.png',dpi=145);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)


if __name__=='__main__': main()
