"""Select a reviewed original vehicle component, protecting ground and trees."""
import time


def select_vehicle_remnant(points, rgb, previous_removed, road_z, config, guard=None):
    """Return (additional removal, raw component mask, evidence).

    Connectivity is computed before old deletions to recover the recognizable
    vehicle body; only currently retained red points may be removed.
    """
    import numpy as np
    from scipy.spatial import cKDTree
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    p=np.asarray(points);rgb=np.asarray(rgb);old=np.asarray(previous_removed);floor=np.asarray(road_z)
    if p.ndim!=2 or p.shape[1]!=3 or any(a.shape!=(len(p),) for a in [rgb,old,floor]):
        raise ValueError('points and evidence arrays must align')
    bounds=np.asarray(config['scope_xy'],float)
    low=float(config['component_min_height_m']);high=float(config['component_max_height_m'])
    keep_ground=float(config['delete_min_height_m']);radius=float(config['connection_radius_m'])
    if bounds.shape!=(2,2) or not np.isfinite(bounds).all() or np.any(bounds[:,0]>=bounds[:,1]):
        raise ValueError('finite ordered XY scope required')
    if not (0<low<=keep_ground<high) or not radius>0:
        raise ValueError('positive ordered height/radius thresholds required')
    h=p[:,2]-floor
    eligible=(np.isfinite(p).all(axis=1)&np.isfinite(h)&(rgb==0xff0000)&
              (p[:,0]>=bounds[0,0])&(p[:,0]<=bounds[0,1])&
              (p[:,1]>=bounds[1,0])&(p[:,1]<=bounds[1,1]))
    take=np.flatnonzero(eligible)
    take=take[(h[take]>=low)&(h[take]<=high)]
    body=np.zeros(len(p),bool);remove=np.zeros(len(p),bool)
    if not len(take):return remove,body,{'raw_component_points':0,'additional_removed':0}
    began=time.monotonic();q=p[take];tree=cKDTree(q)
    distance,seed=tree.query(np.asarray(config['seed_xyz'],float),k=1)
    if distance>config.get('maximum_seed_distance_m',.5):
        raise ValueError('no observed vehicle return near reviewed seed')
    pairs=tree.query_pairs(radius,output_type='ndarray')
    graph=coo_matrix((np.ones(len(pairs),np.uint8),(pairs[:,0],pairs[:,1])),shape=(len(q),len(q)))
    count,labels=connected_components(graph,directed=False)
    chosen=take[labels==labels[seed]]
    body[chosen]=True
    remove[chosen]=~old[chosen].astype(bool)&(h[chosen]>keep_ground)
    if guard is not None:guard.checkpoint(time.monotonic()-began)
    evidence=dict(raw_component_points=len(chosen),additional_removed=int(remove.sum()),
                  already_removed_component_points=int((body&old).sum()),
                  protected_low_remaining_points=int((~old[chosen]&(h[chosen]<=keep_ground)).sum()),
                  original_vehicle_bounds=[p[chosen].min(axis=0).tolist(),p[chosen].max(axis=0).tolist()],
                  additional_height_range=[float(h[remove].min()),float(h[remove].max())] if remove.any() else [],
                  seed_distance_m=float(distance),component_count=count)
    return remove,body,evidence
