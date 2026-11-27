"""Local measured-road repair and explicitly inferred road/curb geometry."""


def road_z(xy, config):
    import numpy as np
    xy=np.asarray(xy,float)
    d=xy-np.asarray(config['coordinate_origin_xy'])
    x,y=d[:,0],d[:,1]
    return np.column_stack((np.ones(len(d)),x,y,x*x,x*y,y*y)).dot(config['road_coefficients'])


def curb_x(y,config):
    import numpy as np
    return config['curb_coefficients'][0]+config['curb_coefficients'][1]*(np.asarray(y)-125.)


def curb_height(y,config):
    import numpy as np
    return config['curb_top_height_coefficients'][0]+config['curb_top_height_coefficients'][1]*(np.asarray(y)-125.)


def road_patch(xy,config):
    import numpy as np
    xy=np.asarray(xy)
    return ((xy[:,1]>=config['repair_y'][0])&(xy[:,1]<=config['repair_y'][1])&
            (xy[:,0]>=curb_x(xy[:,1],config)+config['road_curb_inset_m'])&
            (xy[:,0]<=config['repair_east_x']))


def measured_decisions(points,labels,old_remove,config):
    """Only confirmed road-side surface is relabelled; trees/curb are outside."""
    import numpy as np
    from scipy.spatial import cKDTree
    p=np.asarray(points);lab=np.asarray(labels);old=np.asarray(old_remove,bool)
    inside=road_patch(p[:,:2],config);floor=road_z(p[:,:2],config);dz=p[:,2]-floor
    candidates=inside&(np.abs(dz)<=config['ground_tolerance_m'])&(lab!=2)
    # Neighbor confirmation uses measured surface returns, never inferred points.
    support=((np.abs(dz)<=config['ground_tolerance_m'])&
             (p[:,0]>=curb_x(p[:,1],config)+config['road_curb_inset_m']))
    q=np.flatnonzero(candidates);ground=np.zeros(len(p),bool)
    if len(q) and support.sum()>=6:
        tree=cKDTree(p[support,:2]);support_points=p[support]
        distance,j=tree.query(p[q,:2],k=12,distance_upper_bound=.75)
        for index,dist,near in zip(q,distance,j):
            near=near[np.isfinite(dist)]
            if len(near)<6:continue
            nb=support_points[near]
            cov=np.cov(nb[:,:2].T)
            if np.linalg.eigvalsh(cov)[0]>.001 and np.std(nb[:,2]-road_z(nb[:,:2],config))<.028:
                ground[index]=True
    after=lab.copy();after[ground]=2
    remove=old.copy();remove[ground]=False
    # Here the actual curb (not the earlier color edge) defines the road edge.
    curb_uncertain=((p[:,0]-curb_x(p[:,1],config)<=config['curb_uncertainty_distance_m'])&
                    (dz<=curb_height(p[:,1],config)+config['curb_uncertainty_height_margin_m']))
    vehicle=(inside&(after!=2)&(dz>config['object_min_height_m'])&
             (dz<config['object_max_height_m'])&~curb_uncertain)
    remove[vehicle]=True
    return after,remove,dict(inside=inside,road_z=floor,delta_z=dz,ground=ground,vehicle=vehicle,
                            curb_uncertain=inside&(after!=2)&curb_uncertain)


def infer_missing_surfaces(points,labels,removed,config):
    import numpy as np
    from scipy.spatial import cKDTree
    p=np.asarray(points);keep=~removed
    ys=np.arange(config['repair_y'][0],config['repair_y'][1]+1.e-5,config['road_grid_m'])
    left=curb_x(ys,config)+config['road_curb_inset_m']+.005
    count=int(np.ceil(np.max(config['repair_east_x']-left)/config['road_grid_m']))+1
    x=left[:,None]+(config['repair_east_x']-left[:,None])*np.linspace(0,1,count)[None,:]
    y=np.repeat(ys[:,None],count,axis=1)
    xy=np.column_stack((x.ravel(),y.ravel()))
    road=np.column_stack((xy,road_z(xy,config)))
    measured_blue=p[keep&(labels==2)]
    distance,_=cKDTree(measured_blue[:,:2]).query(xy)
    fill=distance>config['road_measured_clearance_m']
    # Preserve small measured curb footprints rather than painting road beneath
    # the ambiguous low returns protected by measured_decisions.
    dz=p[:,2]-road_z(p[:,:2],config)
    curb_uncertain=(keep&(labels!=2)&road_patch(p[:,:2],config)&
                    (p[:,0]-curb_x(p[:,1],config)<=config['curb_uncertainty_distance_m'])&
                    (dz>config['object_min_height_m'])&
                    (dz<=curb_height(p[:,1],config)+config['curb_uncertainty_height_margin_m']))
    if np.any(curb_uncertain):
        curb_distance,_=cKDTree(p[curb_uncertain,:2]).query(xy)
        fill &= curb_distance>.10
    road=road[fill];road_distance=distance[fill]
    ys=np.arange(config['repair_y'][0],config['repair_y'][1]+1.e-5,config['curb_along_grid_m'])
    cx=curb_x(ys,config);z0=road_z(np.column_stack((cx,ys)),config);height=curb_height(ys,config)
    # Face shares the road elevation at its foot and the measured top profile.
    levels=np.linspace(0,1,6)
    face=np.column_stack((np.repeat(cx,6),np.repeat(ys,6),(z0[:,None]+height[:,None]*levels).ravel()))
    offsets=np.array([-.05,-.10])
    cap=np.column_stack(((cx[:,None]+offsets).ravel(),np.repeat(ys,2),np.repeat(z0+height,2)))
    curb=np.vstack((face,cap));kind=np.r_[np.full(len(face),2,np.uint8),np.full(len(cap),3,np.uint8)]
    nearby=(keep&(labels!=2)&(p[:,1]>=ys.min()-.5)&(p[:,1]<=ys.max()+.5)&
           (np.abs(p[:,0]-curb_x(p[:,1],config))<.4)&
           (p[:,2]-road_z(p[:,:2],config)>-.08)&(p[:,2]-road_z(p[:,:2],config)<.25))
    distance,_=cKDTree(p[nearby]).query(curb)
    fill=distance>config['curb_measured_clearance_m']
    return road.astype('<f4'),curb[fill].astype('<f4'),dict(road_distance=road_distance,
          curb_distance=distance[fill],curb_kind=kind[fill])
