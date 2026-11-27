"""Conservative isolated-red cleanup inside an already accepted blue road.

This classifies deletion candidates, never recolors points or infers new roads.
Numerical imports are delayed until the caller has activated ResourceGuard.
"""
DEFAULTS = {
    'blue_radius_m': .8, 'blue_neighbor_count': 48, 'minimum_blue_support': 12,
    'minimum_blue_inlier_fraction': .90, 'maximum_plane_mad_m': .02,
    'maximum_plane_slope': .30, 'maximum_floor_distance_m': .06,
    'angular_support_min_radius_m': .20, 'minimum_angular_sectors': 6,
    'maximum_angular_gap_degrees': 120., 'red_isolation_radius_m': .25,
    'maximum_other_red_neighbors': 0, 'column_radius_m': .16,
    'column_min_height_m': .10, 'column_max_height_m': 1.0,
    'candidate_blue_xy_distance_m': .45, 'candidate_nearest_height_band_m': .20,
}


def evaluate_candidate(point, blue_neighbors, other_red_neighbors, config=None):
    """Evaluate one red point; red neighbors MUST exclude its original row.

    Returns (remove, reason, diagnostics). Caller additionally protects every
    blue point and all previous reviewed red-boundary corrections.
    """
    import numpy as np
    cfg = dict(DEFAULTS)
    if config:
        cfg.update(config)
    p = np.asarray(point, float)[:3]
    blue = np.asarray(blue_neighbors, float).reshape(-1, 3)
    red = np.asarray(other_red_neighbors, float).reshape(-1, 3)
    diag = {}
    if not np.isfinite(p).all() or not np.isfinite(blue).all() or not np.isfinite(red).all():
        return False, 'nonfinite', diag
    delta_red = red-p
    neighbors = int((np.linalg.norm(delta_red, axis=1) <= cfg['red_isolation_radius_m']).sum())
    diag['other_red_within_radius'] = neighbors
    if neighbors > cfg['maximum_other_red_neighbors']:
        return False, 'red_cluster', diag
    column = ((np.linalg.norm(delta_red[:, :2], axis=1) <= cfg['column_radius_m']) &
              (delta_red[:, 2] >= cfg['column_min_height_m']) &
              (delta_red[:, 2] <= cfg['column_max_height_m']))
    if column.any():
        return False, 'vertical_object_support', diag
    delta = blue[:, :2]-p[:2]
    radius = np.linalg.norm(delta, axis=1)
    select = radius <= cfg['blue_radius_m']
    blue = blue[select]; delta = delta[select]; radius = radius[select]
    if len(blue) < cfg['minimum_blue_support']:
        return False, 'sparse_blue_support', diag
    matrix = np.column_stack((delta, np.ones(len(blue))))
    if np.linalg.eigvalsh(np.cov(delta.T))[0] < .01:
        return False, 'degenerate_support', diag
    keep = np.ones(len(blue), bool)
    for _ in range(4):
        if keep.sum() < cfg['minimum_blue_support']:
            return False, 'unstable_blue_plane', diag
        plane = np.linalg.lstsq(matrix[keep], blue[keep, 2], rcond=None)[0]
        residual = blue[:, 2]-matrix.dot(plane)
        median = np.median(residual[keep])
        mad = 1.4826*np.median(np.abs(residual[keep]-median))
        keep = np.abs(residual-median) <= max(.012, min(.04, 3*mad))
    if keep.sum() < cfg['minimum_blue_support'] or keep.mean() < cfg['minimum_blue_inlier_fraction']:
        return False, 'conflicting_blue_layers', diag
    plane = np.linalg.lstsq(matrix[keep], blue[keep, 2], rcond=None)[0]
    residual = blue[keep, 2]-matrix[keep].dot(plane)
    mad = float(1.4826*np.median(np.abs(residual-np.median(residual))))
    dz = float(p[2]-plane[2])
    diag.update(blue_support=int(keep.sum()), plane_mad_m=mad, floor_z=float(plane[2]),
                height_residual_m=dz, plane_slope=float(np.linalg.norm(plane[:2])))
    if mad > cfg['maximum_plane_mad_m'] or np.max(np.abs(residual)) > .05:
        return False, 'rough_blue_surface', diag
    if np.linalg.norm(plane[:2]) > cfg['maximum_plane_slope']:
        return False, 'steep_blue_surface', diag
    if abs(dz) > cfg['maximum_floor_distance_m']:
        return False, 'away_from_road_surface', diag
    surrounding = keep & (radius >= cfg['angular_support_min_radius_m'])
    angles = np.sort(np.mod(np.arctan2(delta[surrounding, 1], delta[surrounding, 0]), 2*np.pi))
    if len(angles) < cfg['minimum_blue_support']:
        return False, 'insufficient_surrounding_blue', diag
    sectors = len(np.unique(np.floor(angles/(np.pi/4)).astype(int)))
    gap = float(np.degrees(np.max(np.diff(np.r_[angles, angles[0]+2*np.pi]))))
    diag.update(angular_sectors=sectors, maximum_angular_gap_degrees=gap)
    if sectors < cfg['minimum_angular_sectors'] or gap > cfg['maximum_angular_gap_degrees']:
        return False, 'road_edge_or_open_gap', diag
    return True, 'isolated_red_on_supported_road', diag
