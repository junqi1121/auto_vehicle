"""Map-only spatial queries, route stations, and original-point classification.

Import after ResourceGuard has configured numerical thread limits. No ROS,
model inference, GPU, or filesystem mutation is performed by this module.
"""
import time
import numpy as np


def inside_polygons(xy, polygons):
    result = np.zeros(len(xy), dtype=bool)
    for polygon in polygons or ():
        vertices = np.asarray(polygon.get('points', polygon) if isinstance(polygon, dict) else polygon, dtype=float)
        if vertices.ndim != 2 or vertices.shape[1] != 2 or len(vertices) < 3:
            raise ValueError('exclusion polygon must contain at least three XY vertices')
        x, y = xy[:, 0], xy[:, 1]
        hit = np.zeros(len(xy), dtype=bool)
        boundary = np.zeros(len(xy), dtype=bool)
        x0, y0 = vertices[-1]
        for x1, y1 in vertices:
            dx, dy = x1 - x0, y1 - y0
            if dy:
                hit ^= ((y0 > y) != (y1 > y)) & (x < dx * (y - y0) / dy + x0)
            cross = (x - x0) * dy - (y - y0) * dx
            boundary |= ((np.abs(cross) < 1e-7 * max(1., abs(dx) + abs(dy))) &
                         (x >= min(x0, x1) - 1e-7) & (x <= max(x0, x1) + 1e-7) &
                         (y >= min(y0, y1) - 1e-7) & (y <= max(y0, y1) + 1e-7))
            x0, y0 = x1, y1
        result |= hit | boundary
    return result


class MapTiles:
    """Read-only XYZ/feature-index lookup, without a whole-map 3-D tree."""
    def __init__(self, points, corner_count, guard, tile_size=10.):
        self.points = points
        self.corner_count = int(corner_count)
        self.tile_size = float(tile_size)
        began = time.monotonic()
        self.origin = np.floor(np.nanmin(points[:, :2], axis=0) / self.tile_size) * self.tile_size
        if not np.isfinite(points[:, :3]).all():
            raise ValueError('map contains nonfinite XYZ; explicit input repair is required')
        ij = np.floor((points[:, :2] - self.origin) / self.tile_size).astype(np.int32)
        self.shape = ij.max(axis=0) + 1
        keys = ij[:, 0].astype(np.int64) + int(self.shape[0]) * ij[:, 1]
        del ij
        self.order = np.argsort(keys, kind='stable')
        unique, starts, counts = np.unique(keys[self.order], return_index=True, return_counts=True)
        self.lookup = {int(k): (int(s), int(s+c)) for k, s, c in zip(unique, starts, counts)}
        guard.checkpoint(time.monotonic() - began)

    def indices(self, center, radius):
        center = np.asarray(center)
        lo = np.floor((center[:2] - radius - self.origin) / self.tile_size).astype(int)
        hi = np.floor((center[:2] + radius - self.origin) / self.tile_size).astype(int)
        parts = []
        for y in range(max(0, lo[1]), min(self.shape[1]-1, hi[1])+1):
            for x in range(max(0, lo[0]), min(self.shape[0]-1, hi[0])+1):
                span = self.lookup.get(int(x + self.shape[0]*y))
                if span:
                    parts.append(self.order[span[0]:span[1]])
        if not parts:
            return np.empty(0, dtype=np.int64)
        ids = np.concatenate(parts)
        delta = self.points[ids, :2] - center[:2]
        return ids[(delta * delta).sum(axis=1) <= radius * radius]

    def query(self, center, radius):
        ids = self.indices(center, radius)
        return self.points[ids[ids >= self.corner_count], :3], self.points[ids[ids < self.corner_count], :3]


def route_stations(poses, step=1., max_jump=10.):
    """Resample actual trajectory geometry; do not connect large missing spans."""
    xyz = np.column_stack([poses[k] for k in ('x', 'y', 'z')]).astype(float)
    valid = np.isfinite(xyz).all(axis=1)
    if not valid.all():
        raise ValueError('trajectory contains nonfinite coordinates')
    jumps = np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1)
    cuts = np.r_[0, np.flatnonzero(jumps > max_jump) + 1, len(xyz)]
    result = []
    for chain_id, (first, last) in enumerate(zip(cuts[:-1], cuts[1:])):
        path = xyz[first:last]
        if len(path) < 2:
            continue
        keep = np.r_[True, np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1) > .02]
        source = np.arange(first, last)[keep]
        path = path[keep]
        if len(path) < 2:
            continue
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
        positions = np.arange(0., arc[-1] + .001, step)
        for s in positions:
            center = np.array([np.interp(s, arc, path[:, j]) for j in range(3)])
            before, after = max(0., s-2.), min(arc[-1], s+2.)
            forward = np.array([np.interp(after, arc, path[:, j]) - np.interp(before, arc, path[:, j]) for j in range(2)])
            length = np.linalg.norm(forward)
            if length < .05:
                continue
            forward /= length
            nearest = int(np.argmin(np.abs(arc-s)))
            result.append({'index': len(result), 'pose_index': int(source[nearest]),
                           'chain_id': int(chain_id), 's': float(s),
                           'center': center, 'forward': forward,
                           'lateral': np.array([-forward[1], forward[0]]),
                           'branch': False})
    return result


def profile_at(record, u, longitudinal=None):
    """Preserve unknown gaps: interpolation through NaN never invents a floor."""
    knots = np.asarray(record['profile_u'], dtype=float)
    heights = np.asarray(record['profile_z'], dtype=float)
    if len(knots) < 2 or knots.shape != heights.shape:
        return np.full(np.asarray(u).shape, np.nan)
    z = np.interp(u, knots, heights, left=np.nan, right=np.nan)
    if longitudinal is not None:
        z = z + float(record['plane'][0]) * longitudinal
    return z


def classify_original_points(points, spatial, records, polygons, guard,
                             longitudinal_half=.65, height_tolerance=.08,
                             boundary_margin=.10, layer_conflict=.15):
    """Color original points by local surface, never by an entire XY prism.

    Unknown=0, observed geometric nonroad=1, road=2. A valid road observation
    can supersede another section's outside-corridor observation at a junction.
    Conflicting surface layers stay unknown, and explicit exclusions win.
    """
    n = len(points)
    labels = np.zeros(n, dtype=np.uint8)
    confidence = np.zeros(n, dtype=np.float32)
    provenance = np.zeros(n, dtype=np.uint8)  # 0 none, 1 measured pair, 2 short-gap interpolation
    z_min = np.full(n, np.inf, dtype=np.float32)
    z_max = np.full(n, -np.inf, dtype=np.float32)
    confirmed = [r for r in records if r.get('valid', False)]
    for count, record in enumerate(confirmed):
        guard.check_stop(); began = time.monotonic()
        center = np.asarray(record['center'], dtype=float)
        forward = np.asarray(record['forward'], dtype=float)[:2]
        lateral = np.asarray(record['lateral'], dtype=float)[:2]
        left, right = float(record['road_left']), float(record['road_right'])
        if not right < left:
            raise ValueError('road boundaries must use signed lateral offsets: right < left')
        radius = max(abs(left), abs(right)) + 2.0
        ids = spatial.indices(center, radius)
        delta = points[ids, :2] - center[:2]
        # Elementwise XY projection avoids starting BLAS worker pools for a
        # two-column operation (which can spin during cooperative cooldown).
        s = delta[:, 0]*forward[0] + delta[:, 1]*forward[1]
        u = delta[:, 0]*lateral[0] + delta[:, 1]*lateral[1]
        strip = np.abs(s) <= longitudinal_half
        ids, s, u = ids[strip], s[strip], u[strip]
        z = profile_at(record, u, s)
        known = np.isfinite(z)
        inside = (u >= right + boundary_margin) & (u <= left - boundary_margin)
        # Near a reliable curb, the raised outside surface is nonroad. Further
        # away, a different roadway or a disconnected surface may be unknown.
        nearby = (u >= right-1.) & (u <= left+1.)
        observed = known & nearby
        provisional_nonroad = observed & (labels[ids] == 0)
        labels[ids[provisional_nonroad]] = 1
        candidates = known & inside
        cids = ids[candidates]
        z_min[cids] = np.minimum(z_min[cids], z[candidates])
        z_max[cids] = np.maximum(z_max[cids], z[candidates])
        dz = np.full(len(ids), np.inf)
        dz[known] = np.abs(points[ids[known], 2] - z[known])
        road = candidates & (dz <= height_tolerance)
        selected = ids[road]
        strength = float(record.get('confidence', .7)) * (1. - .4*dz[road]/height_tolerance)
        stronger = strength >= confidence[selected]
        confidence[selected[stronger]] = strength[stronger]
        provenance[selected[stronger]] = 2 if record.get('interpolated', False) else 1
        labels[selected] = 2
        guard.checkpoint(time.monotonic() - began)
        if count % 50 == 0 or count+1 == len(confirmed):
            print('CLASSIFY %d/%d'%(count+1, len(confirmed)), flush=True)
    conflicts = 0
    excluded_count = 0
    for first in range(0, n, 100000):
        began = time.monotonic(); last = min(n, first+100000)
        # Subtract only locations that actually received a surface hypothesis.
        good = np.isfinite(z_min[first:last]) & np.isfinite(z_max[first:last])
        conflict = np.zeros(last-first, dtype=bool)
        conflict[good] = (z_max[first:last][good]-z_min[first:last][good]) > layer_conflict
        conflicts += int(np.count_nonzero(conflict & (labels[first:last] == 2)))
        local = labels[first:last]
        local[conflict] = 0
        exclude = inside_polygons(points[first:last, :2], polygons)
        excluded_count += int(exclude.sum())
        local[exclude] = 1
        confidence[first:last][local != 2] = 0
        provenance[first:last][local != 2] = 0
        guard.checkpoint(time.monotonic()-began)
    del z_min, z_max
    return labels, confidence, provenance, {
        'height_tolerance_m': height_tolerance, 'boundary_inset_m': boundary_margin,
        'section_longitudinal_half_m': longitudinal_half,
        'layer_conflict_points_returned_unknown': conflicts,
        'explicitly_excluded_points': excluded_count,
        'labels': {'0': 'unknown_display_red', '1': 'geometric_nonroad_red', '2': 'road_blue'},
        'road_points': int((labels == 2).sum()), 'nonroad_points': int((labels == 1).sum()),
        'unknown_points': int((labels == 0).sum()),
    }


def jsonable(value):
    if isinstance(value, np.ndarray):
        return jsonable(value.tolist())
    if isinstance(value, np.generic):
        return jsonable(value.item())
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value
