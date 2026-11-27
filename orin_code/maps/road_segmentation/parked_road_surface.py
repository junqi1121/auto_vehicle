"""Camber-aware local road interpolation for a finite reviewed parking corridor."""
import time


def road_coordinates(xy, config):
    import numpy as np
    xy = np.asarray(xy, float)
    left = np.polyval(config['left_x_from_y'], xy[:, 1])
    right = np.polyval(config['right_x_from_y'], xy[:, 1])
    return xy[:, 0]-.5*(left+right), left, right


def inside_road(xy, config):
    import numpy as np
    xy = np.asarray(xy)
    _, left, right = road_coordinates(xy, config)
    return ((xy[:, 1] >= config['y_range'][0]) & (xy[:, 1] <= config['y_range'][1]) &
            (xy[:, 0] >= left+config['curb_inset_m']) & (xy[:, 0] <= right-config['curb_inset_m']))


def design(xy, station_y, config):
    import numpy as np
    u, _, _ = road_coordinates(xy, config)
    dy = np.asarray(xy)[:, 1]-station_y
    return np.column_stack((np.ones(len(u)), u, dy, u*u, u*dy))


def robust_fit(matrix, z, cutoff=.07):
    import numpy as np
    keep = np.isfinite(z)
    for _ in range(6):
        if keep.sum() < 20:
            raise ValueError('Insufficient local ground evidence')
        coefficient = np.linalg.lstsq(matrix[keep], z[keep], rcond=None)[0]
        residual = z-matrix.dot(coefficient)
        center = np.median(residual[keep]); mad = 1.4826*np.median(np.abs(residual[keep]-center))
        keep = np.abs(residual-center) <= min(cutoff, max(.025, 3*mad))
    return np.linalg.lstsq(matrix[keep], z[keep], rcond=None)[0], keep


def spatial_medians(points, cell=.20):
    import numpy as np
    xy = np.floor(points[:, :2]/cell).astype(np.int64)
    xy -= xy.min(axis=0)
    key = xy[:, 0]*(int(xy[:, 1].max())+1)+xy[:, 1]
    order = np.argsort(key, kind='stable')
    _, starts, counts = np.unique(key[order], return_index=True, return_counts=True)
    return np.asarray([np.median(points[order[s:s+n], :3], axis=0) for s, n in zip(starts, counts)])


class ParkedRoadSurface:
    def __init__(self, points, labels, is_corner, config, guard=None):
        import numpy as np
        self.config = config
        self.stations = np.unique(np.r_[np.arange(config['y_range'][0], config['y_range'][1], 2.), config['y_range'][1]])
        # Fit windows extend beyond the output interval only for observed support.
        wider = dict(config, y_range=[config['y_range'][0]-4, config['y_range'][1]+4])
        footprint = inside_road(points[:, :2], wider)
        observed_blue = spatial_medians(points[footprint & (labels == 2)])
        self.coefficients = []; self.diagnostics = []
        for station in self.stations:
            began = time.monotonic()
            blue = observed_blue[np.abs(observed_blue[:, 1]-station) <= 4.]
            initial, _ = robust_fit(design(blue[:, :2], station, config), blue[:, 2])
            ids = np.flatnonzero(footprint & ~is_corner & (np.abs(points[:, 1]-station) <= 4.))
            delta = points[ids, 2]-design(points[ids, :2], station, config).dot(initial)
            # Broad asymmetric search only. Final ground classification is tight.
            sample = spatial_medians(points[ids[(delta >= -.15) & (delta <= .10)]])
            coefficient, keep = robust_fit(design(sample[:, :2], station, config), sample[:, 2])
            residual = sample[:, 2]-design(sample[:, :2], station, config).dot(coefficient)
            # Crossfall includes the low right gutter; no single central plane.
            u, _, _ = road_coordinates(sample[keep, :2], config)
            if np.ptp(u) < 3.:
                raise ValueError('Road fit lacks sufficient lateral measured support')
            self.coefficients.append(coefficient)
            self.diagnostics.append(dict(y=float(station), samples=len(sample), inliers=int(keep.sum()),
                                         lateral_range_m=[float(u.min()), float(u.max())],
                                         abs_inlier_residual_p95_m=float(np.quantile(np.abs(residual[keep]), .95))))
            if guard:
                guard.checkpoint(time.monotonic()-began)
        self.coefficients = np.asarray(self.coefficients)

    def predict(self, xy):
        import numpy as np
        xy = np.asarray(xy, float)
        y = xy[:, 1]
        lower = np.clip(np.searchsorted(self.stations, y, side='right')-1, 0, len(self.stations)-2)
        upper = lower+1
        alpha = np.clip((y-self.stations[lower])/(self.stations[upper]-self.stations[lower]), 0, 1)
        first = np.sum(design(xy, self.stations[lower], self.config)*self.coefficients[lower], axis=1)
        last = np.sum(design(xy, self.stations[upper], self.config)*self.coefficients[upper], axis=1)
        return first*(1-alpha)+last*alpha


def measured_ground_candidates(points, labels, surface, config, guard=None):
    """Recover actual low points with nearby horizontal measured support."""
    import numpy as np
    from scipy.spatial import cKDTree
    floor = surface.predict(points[:, :2])
    inside = inside_road(points[:, :2], config)
    candidates = np.flatnonzero(inside & (labels != 2) & (np.abs(points[:, 2]-floor) <= config['ground_tolerance_m']))
    selected = np.zeros(len(points), bool)
    tree = cKDTree(points[:, :3])
    diagnostics = np.zeros((len(candidates), 3))
    for first in range(0, len(candidates), 64):
        began = time.monotonic()
        for row in range(first, min(first+64, len(candidates))):
            i = candidates[row]
            distance, near = tree.query(points[i, :3], k=24, distance_upper_bound=.35)
            near = near[np.isfinite(distance)]
            if len(near) < 8:
                continue
            local = points[near, :3].astype(float)
            covariance = np.cov(local.T)
            eigenvalues, eigenvectors = np.linalg.eigh(covariance)
            normal_z = abs(eigenvectors[2, 0])
            roughness = float(np.sqrt(max(0., eigenvalues[0])))
            spread = float(eigenvalues[1])
            diagnostics[row] = [normal_z, roughness, spread]
            selected[i] = normal_z >= .90 and roughness <= .025 and spread >= .0008
        if guard:
            guard.checkpoint(time.monotonic()-began)
    return selected, floor, candidates, diagnostics


def update_local_labels_and_removal(points, before, previous_removed, added_ground, floor, config):
    import numpy as np
    inside = inside_road(points[:, :2], config)
    after = before.copy(); after[added_ground & inside] = 2
    removal = previous_removed.copy()
    removal[after == 2] = False
    removal |= inside & (after != 2) & (np.abs(points[:, 2]-floor) <= 1.7+1.e-8)
    return after, removal, inside
