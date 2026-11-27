#!/usr/bin/env python3
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard


def main():
    out=ROOT/'outputs_vehicle_completion';out.mkdir(exist_ok=True)
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from vehicle_completion_geometry import measured_decisions,infer_missing_surfaces,curb_x
        with np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz') as a:p=a['points'];ids=a['source_indices'];rgb=a['rgb']
        with np.load(ROOT/'outputs_parked_road/full/labels.npz') as a:labels=a['label'][ids]
        assert np.array_equal(labels==2,rgb==255)
        old=np.load(ROOT/'outputs_vehicle_remnant_clean/removal_mask.npy',mmap_mode='r')[ids]
        config=json.loads((out/'independent_curb_completion_geometry.json').read_text())
        config.update(repair_y=[121.8,127.6],repair_east_x=-55.,road_curb_inset_m=.08,
                      ground_tolerance_m=.045,object_min_height_m=.075,object_max_height_m=1.85,
                      curb_uncertainty_distance_m=.17,curb_uncertainty_height_margin_m=.035,
                      road_grid_m=.10,road_measured_clearance_m=.11,curb_along_grid_m=.08,curb_measured_clearance_m=.055)
        began=time.monotonic();after,remove,evidence=measured_decisions(p,labels,old,config)
        guard.checkpoint(time.monotonic()-began)
        began=time.monotonic();road,curb,inference=infer_missing_surfaces(p,after,remove,config)
        guard.checkpoint(time.monotonic()-began)
        (ROOT/'vehicle_completion_constraint.json').write_text(json.dumps(config,indent=2)+'\n')
        np.savez(out/'local_decisions.npz',source_indices=ids,before=labels,after=after,previous_remove=old,remove=remove,**evidence)
        np.savez(out/'inferred_geometry.npz',road=road,curb=curb,**inference)
        changes=after!=labels
        report=dict(additional_removed_red=int((remove&~old).sum()),restored_measured_ground=int((old&~remove).sum()),
                    measured_red_to_blue=int(changes.sum()),inferred_road=len(road),inferred_curb=len(curb),
                    changes_outside_road_patch=int(((changes|(remove!=old))&~evidence['inside']).sum()),
                    new_removal_height_range=np.quantile(evidence['delta_z'][remove&~old],[0,1]).tolist(),
                    all_old_blue_retained=bool(not np.any(remove&(labels==2))))
        (out/'local_report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,3,figsize=(16,10))
        local=(p[:,0]>-59.5)&(p[:,0]<-54.5)&(p[:,1]>121.5)&(p[:,1]<128)&(p[:,2]>.5*-1)&(p[:,2]<2.)
        for col in range(3):
            lab=labels if col==0 else after;deleted=old if col==0 else remove
            for b,color in [(False,'red'),(True,'blue')]:
                take=local&~deleted&((lab==2)==b)
                axes[0,col].scatter(p[take,0],p[take,1],s=1,c=color,alpha=.65)
                axes[1,col].scatter(p[take,0],p[take,2],s=1,c=color,alpha=.65)
            if col==2:
                axes[0,col].scatter(road[:,0],road[:,1],s=2,c='#00baba',label='Inferred road')
                axes[0,col].scatter(curb[:,0],curb[:,1],s=2,c='orange',label='Inferred curb')
                axes[1,col].scatter(road[:,0],road[:,2],s=2,c='#00baba')
                axes[1,col].scatter(curb[:,0],curb[:,2],s=2,c='orange');axes[0,col].legend(fontsize=8)
            y=np.array([121.5,128]);axes[0,col].plot(curb_x(y,config),y,c='green',lw=1)
            axes[0,col].set_title(['Current measured map','Measured road repair','Measured + inferred road / curb'][col],fontsize=9)
            axes[0,col].set_aspect('equal');axes[0,col].set_ylabel('Map Y');axes[1,col].set_ylabel('Map Z')
            for ax in axes[:,col]:ax.set_xlabel('Map X');ax.grid(alpha=.2)
        began=time.monotonic();fig.tight_layout();fig.savefig(out/'completion_before_after.png',dpi=150);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)


if __name__=='__main__':main()
