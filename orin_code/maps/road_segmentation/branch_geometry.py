"""Conservative geometry-only branch search attached to verified main-road openings.

No bag, image, model, filesystem, environment, or ROS operations are performed.
The caller supplies bounded local map queries and the same cross-section
analyzer/refiner used for the main road. An absence of a driven trajectory is
never a rejection condition. A disconnected flat platform is never a seed.
"""

from dataclasses import asdict, dataclass, fields
import math

import numpy as np


@dataclass(frozen=True)
class BranchConfig:
    min_width: float = 3.0
    max_width: float = 20.0
    min_opening_length: float = 2.0
    max_opening_length: float = 14.0
    reference_radius: float = 18.0
    boundary_retreat: float = 1.5
    boundary_agreement: float = 1.5
    step: float = 1.0
    max_length: float = 18.0
    query_radius: float = 12.0
    minimum_reliable_length: float = 5.0
    max_uncertain_length: float = 1.0
    max_layer_departure: float = 0.65
    max_grade: float = 0.15
    bridge_step: float = 0.5
    bridge_radius: float = 0.45
    bridge_height_tolerance: float = 0.18
    bridge_max_step: float = 0.08
    bridge_min_points: int = 3
    corner_min_height: float = 0.04
    corner_max_height: float = 0.40
    corner_bin_width: float = 0.25
    corner_longitudinal_bins: int = 3
    max_direction_trials: int = 3
    max_openings: int = 100

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError('branch %s must be positive and finite' % field.name)
        if self.min_width > self.max_width or self.min_opening_length > self.max_opening_length:
            raise ValueError('branch minimum exceeds maximum')
        if self.max_length > 18.0 or self.query_radius > 18.0:
            raise ValueError('branch reach and query radius must not exceed 18 m')


def _get(config, key, default):
    return config.get(key, default) if isinstance(config, dict) else getattr(config, key, default)


def _configuration(config):
    if isinstance(config, dict):
        options = config.get('branch', {})
        allowed = {field.name for field in fields(BranchConfig)}
        unknown = set(options) - allowed
        if unknown:
            raise ValueError('unknown branch options: %s' % sorted(unknown))
        branch = BranchConfig(**options)
        core = config.get('curb')
        if core is None:
            core = {k: v for k, v in config.items() if k not in ('branch', 'exclusion_polygons')}
        polygons = config.get('exclusion_polygons', [])
    else:
        branch, core, polygons = BranchConfig(), config, []
    parsed = []
    for polygon in polygons:
        points = polygon.get('points') if isinstance(polygon, dict) else polygon
        points = np.asarray(points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
            raise ValueError('exclusion polygons require finite Nx2 vertices')
        parsed.append(points)
    return branch, core, parsed


def _unit(value):
    vector = np.asarray(value, dtype=np.float64)[:2]
    norm = np.linalg.norm(vector)
    if vector.shape != (2,) or not np.isfinite(vector).all() or norm < 1e-8:
        raise ValueError('invalid section direction')
    return vector / norm


def _side(record, side, raw=True):
    key = 'left' if side > 0 else 'right'
    value = record.get('road_' + key)
    if value is None or not np.isscalar(value) or not np.isfinite(value) or side * value <= 0:
        return None
    if raw and not record.get(key + '_valid', record.get('geometric_valid', record.get('valid', False))):
        return None
    return float(value)


def _reliable(record):
    return (bool(record.get('valid')) and not record.get('interpolated', False)
            and _side(record, 1) is not None and _side(record, -1) is not None)


def _plane(record, sensor_height):
    value = np.asarray(record.get('plane', []), dtype=np.float64)
    if value.shape == (3,) and np.isfinite(value).all():
        return value
    return np.array([0., 0., float(record['center'][2]) - sensor_height])


def _height(record, xy, sensor_height):
    forward = _unit(record['forward'])
    lateral = np.array([-forward[1], forward[0]])
    delta = np.asarray(xy) - np.asarray(record['center'])[:2]
    plane = _plane(record, sensor_height)
    along = delta[..., 0]*forward[0] + delta[..., 1]*forward[1]
    across = delta[..., 0]*lateral[0] + delta[..., 1]*lateral[1]
    return plane[2] + plane[0]*along + plane[1]*across


def _inside(point, polygon):
    x, y = point
    inside = False
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        cross = np.cross(b - a, np.asarray(point) - a)
        if abs(cross) <= 1e-9 and np.sum((np.asarray(point)-a)*(np.asarray(point)-b)) <= 1e-9:
            return True
        if (a[1] > y) != (b[1] > y):
            if x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
                inside = not inside
    return inside


def _segments_intersect(a, b, c, d):
    ab_c, ab_d = np.cross(b-a, c-a), np.cross(b-a, d-a)
    cd_a, cd_b = np.cross(d-c, a-c), np.cross(d-c, b-c)
    if ab_c * ab_d < -1e-12 and cd_a * cd_b < -1e-12:
        return True
    for cross, point, first, last in ((ab_c, c, a, b), (ab_d, d, a, b),
                                      (cd_a, a, c, d), (cd_b, b, c, d)):
        if abs(cross) <= 1e-9 and np.sum((point-first)*(point-last)) <= 1e-9:
            return True
    return False


def _excluded(shape, polygons):
    shape = np.asarray(shape, dtype=np.float64)
    for polygon in polygons:
        if any(_inside(point, polygon) for point in shape):
            return True
        if len(shape) >= 3 and any(_inside(point, shape) for point in polygon):
            return True
        edges = list(zip(shape, np.roll(shape, -1, axis=0)))
        if any(_segments_intersect(a, b, c, d) for a, b in edges
               for c, d in zip(polygon, np.roll(polygon, -1, axis=0))):
            return True
    return False


def _openings(main_records, config):
    groups = {}
    for record in main_records:
        groups.setdefault(record.get('chain_id', 0), []).append(record)
    proposals, rejected = [], []
    for chain_id, original in groups.items():
        records = sorted(original, key=lambda r: (float(r['s']), int(r.get('index', 0))))
        positions = np.asarray([r['s'] for r in records], dtype=np.float64)
        good = np.asarray([_reliable(r) for r in records])
        if len(records) < 3:
            continue
        spacing = float(np.median(np.diff(positions)[np.diff(positions) > 0])) if np.any(np.diff(positions) > 0) else 1.
        for side in (1, -1):
            flagged = {}
            for i, record in enumerate(records):
                before = np.flatnonzero(good & (positions < positions[i]) &
                                        (positions >= positions[i] - config.reference_radius))
                after = np.flatnonzero(good & (positions > positions[i]) &
                                       (positions <= positions[i] + config.reference_radius))
                if not len(before) or not len(after):
                    continue
                value = _side(record, side)
                if value is not None:
                    # A retreating but detected edge needs references outside
                    # the immediate opening, not two equally retreated neighbors.
                    before = before[positions[before] <= positions[i] - 4.]
                    after = after[positions[after] >= positions[i] + 4.]
                    if not len(before) or not len(after):
                        continue
                left, right = int(before[-1]), int(after[0])
                a, b = abs(_side(records[left], side)), abs(_side(records[right], side))
                if abs(a-b) > config.boundary_agreement:
                    continue
                expected = (a+b)*.5
                if value is None or abs(value) >= expected + config.boundary_retreat:
                    flagged[i] = (left, right, expected)
            current = []
            runs = []
            for i in sorted(flagged):
                if current and (i != current[-1]+1 or positions[i]-positions[current[-1]] > max(2., spacing*1.75)):
                    runs.append(current); current = []
                current.append(i)
            if current:
                runs.append(current)
            for run in runs:
                middle = run[len(run)//2]
                left, right, expected = flagged[middle]
                extent = float(positions[right]-positions[left])
                # For retreat proposals the four-meter reference margin is not
                # itself the physical opening size.
                if all(_side(records[i], side) is not None for i in run):
                    extent = float(positions[run[-1]]-positions[run[0]]+spacing)
                item = {'chain_id': chain_id, 'main_index': int(records[middle].get('index', middle)),
                        'side': 'left' if side > 0 else 'right', 'opening_length': extent,
                        'center': np.asarray(records[middle]['center']).tolist()}
                if not config.min_opening_length <= extent <= config.max_opening_length:
                    rejected.append(dict(item, accepted=False, reason='opening_length_outside_limits'))
                    continue
                proposals.append((records[middle], records[left], records[right], side, expected, item))
    return proposals, rejected


def _floor(surface, xy, expected, config):
    if not len(surface):
        return None
    distance2 = np.sum((surface[:, :2] - xy)**2, axis=1)
    selected = surface[(distance2 <= config.bridge_radius**2) &
                       (np.abs(surface[:, 2]-expected) <= config.bridge_height_tolerance), 2]
    return float(np.median(selected)) if len(selected) >= config.bridge_min_points else None


def _bridge(surface, start, end, height_at, config, polygons):
    if _excluded(np.array([start, end]), polygons):
        return False, 'bridge_intersects_exclusion'
    count = max(2, int(math.ceil(np.linalg.norm(end-start)/config.bridge_step))+1)
    previous = None
    for ratio in np.linspace(0., 1., count):
        xy = start*(1-ratio)+end*ratio
        height = _floor(surface, xy, height_at(xy), config)
        if height is None:
            return False, 'no_continuous_same_layer_ground_from_main'
        if previous is not None and abs(height-previous) > config.bridge_max_step:
            return False, 'step_between_main_and_branch'
        previous = height
    return True, None


def _directions(corner, origin, normal, height_at, config):
    if not len(corner):
        return []
    # Low structural edges only. Tree crowns and another elevation layer do
    # not participate in the directional proposal.
    relative_z = corner[:, 2] - height_at(corner[:, :2])
    corner = corner[(relative_z >= config.corner_min_height) & (relative_z <= config.corner_max_height)]
    if len(corner) > 8000:
        corner = corner[::int(math.ceil(len(corner)/8000.))]
    proposals = []
    for angle in (0, -10, 10, -20, 20, -30, 30):
        radians = math.radians(angle)
        cosine, sine = math.cos(radians), math.sin(radians)
        forward = np.array([cosine*normal[0]-sine*normal[1],
                            sine*normal[0]+cosine*normal[1]])
        lateral = np.array([-forward[1], forward[0]])
        delta = corner[:, :2]-origin
        # Explicit two-component products avoid dispatching tiny projections
        # to BLAS and its thread-pool busy waits on the shared Jetson host.
        longitudinal = delta[:, 0]*forward[0] + delta[:, 1]*forward[1]
        across = delta[:, 0]*lateral[0] + delta[:, 1]*lateral[1]
        selected = (longitudinal >= 0) & (longitudinal < min(config.max_length, 12.)) & (np.abs(across) <= config.max_width*.5)
        longitudinal, across = longitudinal[selected], across[selected]
        if not len(across):
            continue
        half_bins = int(math.ceil(config.max_width*.5/config.corner_bin_width))
        bin_u = np.clip(np.floor(across/config.corner_bin_width).astype(int)+half_bins, 0, 2*half_bins)
        bin_s = np.floor(longitudinal).astype(int)
        occupancy = np.zeros((2*half_bins+1, 12), dtype=bool)
        occupancy[bin_u, bin_s] = True
        covered = occupancy.copy()
        covered[1:] |= occupancy[:-1]; covered[:-1] |= occupancy[1:]
        support = covered.sum(axis=1)
        centers = (np.arange(len(support))-half_bins+.5)*config.corner_bin_width
        left = np.flatnonzero((centers >= .75) & (support >= config.corner_longitudinal_bins))
        right = np.flatnonzero((centers <= -.75) & (support >= config.corner_longitudinal_bins))
        best = None
        for li in left:
            for ri in right:
                width = centers[li]-centers[ri]
                common = np.flatnonzero(covered[li] & covered[ri])
                if not config.min_width <= width <= config.max_width or len(common) < 2:
                    continue
                span = float(common[-1]-common[0])
                if span < 2.:
                    continue
                score = float(support[li]+support[ri]+span)
                if best is None or score > best['score']:
                    best = {'angle_degrees': angle, 'forward': forward,
                            'score': score, 'paired_span': span, 'proposed_width': float(width)}
        if best is not None:
            proposals.append(best)
    proposals.sort(key=lambda p: (-p['score'], abs(p['angle_degrees'])))
    return proposals[:config.max_direction_trials]


def _raw_pair(record, config):
    left, right = _side(record, 1), _side(record, -1)
    return (left is not None and right is not None and
            config.min_width <= left-right <= config.max_width)


def _trace(origin, direction, height_at, query, analyze_section, refine_sequence,
           core, config, polygons, chain_id, first_index, checkpoint):
    sensor_height = float(_get(core, 'trajectory_to_ground', 2.05))
    forward = _unit(direction)
    lateral = np.array([-forward[1], forward[0]])
    records, previous_edges, previous_z = [], None, None
    next_z = None
    uncertain = 0.
    center_xy = np.asarray(origin, dtype=np.float64).copy()
    stop_reason = 'maximum_search_length'
    for k in range(int(math.floor(config.max_length/config.step))+1):
        checkpoint()
        baseline_z = float(height_at(center_xy))
        target_z = baseline_z if next_z is None else next_z
        center = np.r_[center_xy, target_z+sensor_height]
        surface, corner = query(center, config.query_radius)
        floor = _floor(surface, center_xy, target_z, config)
        if floor is None:
            stop_reason = 'missing_same_layer_center_ground'; break
        record = dict(analyze_section(surface, corner, center, forward, core))
        record.update(center=center.copy(), forward=forward.copy(), lateral=lateral.copy(),
                      chain_id=chain_id, index=first_index+k, s=float(k*config.step), source='branch_geometry')
        plane = np.asarray(record.get('plane', []), dtype=float)
        if plane.shape != (3,) or not np.isfinite(plane).all():
            stop_reason = 'missing_branch_plane'; break
        actual_z = float(plane[2])
        if abs(actual_z-baseline_z) > config.max_layer_departure:
            stop_reason = 'different_elevation_layer'; break
        if previous_z is not None and abs(actual_z-previous_z) > max(config.bridge_max_step, config.max_grade*config.step):
            stop_reason = 'branch_height_discontinuity'; break
        reliable = _raw_pair(record, config)
        if reliable:
            edges = np.array([center_xy+lateral*record['road_left'], center_xy+lateral*record['road_right']])
            corridor = edges if previous_edges is None else np.array([previous_edges[0], edges[0], edges[1], previous_edges[1]])
            if _excluded(corridor, polygons):
                stop_reason = 'branch_corridor_intersects_exclusion'; break
            previous_edges = edges
            uncertain = 0.
        else:
            uncertain += config.step
            if uncertain > config.max_uncertain_length:
                stop_reason = 'insufficient_bilateral_curb_support'; break
        records.append(record)
        previous_z = actual_z
        # Follow a modest centerline displacement without jumping to a side
        # platform; all subsequent slices must independently re-establish curbs.
        adjustment = np.clip((record['road_left']+record['road_right'])*.5, -.25, .25) if reliable else 0.
        next_z = actual_z + float(plane[0])*config.step + float(plane[1])*adjustment
        center_xy = center_xy + forward*config.step + lateral*adjustment
    checkpoint()
    if not records:
        return [], {'stop_reason': stop_reason, 'sections': 0, 'reliable_length': 0.}
    refined = list(refine_sequence(records, core))
    support = [bool(r.get('valid')) and not r.get('interpolated', False) and _raw_pair(r, config) for r in refined]
    longest, run_start = 0., None
    for i, reliable in enumerate(support):
        if reliable:
            if run_start is None:
                run_start = i
            longest = max(longest, float(refined[i]['s']-refined[run_start]['s']))
        else:
            run_start = None
    valid_indices = [i for i, r in enumerate(refined) if r.get('valid')]
    report = {'stop_reason': stop_reason, 'sections': len(records), 'reliable_length': longest,
              'reliable_sections': int(sum(support))}
    if not valid_indices or refined[valid_indices[0]]['s'] > config.max_uncertain_length:
        report['reason'] = 'reliable_branch_not_connected_to_opening'
        return [], report
    if longest < config.minimum_reliable_length:
        report['reason'] = 'less_than_minimum_reliable_branch_length'
        return [], report
    selected = refined[valid_indices[0]:valid_indices[-1]+1]
    if any(not r.get('valid') for r in selected):
        report['reason'] = 'unresolved_gap_inside_branch'
        return [], report
    report['accepted_length'] = float(selected[-1]['s']-selected[0]['s'])
    return selected, report


def detect_branches(main_records, query, analyze_section, refine_sequence, config,
                    guard_callback=None):
    """Return (accepted branch sections, JSON-safe search diagnostics).

    query(center_xyz, radius_m) returns (SurfMap Nx3, CornerMap Nx3).
    analyze_section and refine_sequence use the main-road CurbConfig contract.
    config may be that core config, or a mapping containing ``curb``, optional
    ``branch`` overrides, and ``exclusion_polygons``. The center Z passed to the
    analyzer is expected road height plus core.trajectory_to_ground.
    """
    settings, core, polygons = _configuration(config)
    sensor_height = float(_get(core, 'trajectory_to_ground', 2.05))
    diagnostics = {'version': 1, 'settings': asdict(settings), 'main_sections': len(main_records),
                   'query_count': 0, 'accepted_branches': 0, 'candidates': []}
    def checkpoint():
        if guard_callback is not None:
            guard_callback()
    def local_query(center, radius):
        checkpoint()
        surface, corner = query(center, radius)
        diagnostics['query_count'] += 1
        values = []
        for points in (surface, corner):
            points = np.asarray(points)
            if points.ndim != 2 or points.shape[1] < 3:
                raise ValueError('local map query must return Nx3 surface and corner arrays')
            values.append(np.asarray(points[np.isfinite(points[:, :3]).all(axis=1), :3], dtype=np.float64))
        checkpoint()
        return values
    proposals, rejected = _openings(main_records, settings)
    diagnostics['candidates'].extend(rejected)
    diagnostics['openings_proposed'] = len(proposals)
    if len(proposals) > settings.max_openings:
        diagnostics['unsearched_openings'] = len(proposals)-settings.max_openings
    integer_chains = [int(r.get('chain_id', 0)) for r in main_records if isinstance(r.get('chain_id', 0), (int, np.integer))]
    chain_id = max(integer_chains, default=-1)+1
    next_index = max([int(r.get('index', 0)) for r in main_records], default=-1)+1
    accepted, accepted_origins = [], []
    for main, before, after, side, edge_distance, summary in proposals[:settings.max_openings]:
        checkpoint()
        summary = dict(summary, accepted=False, trials=[])
        forward = _unit(main['forward'])
        normal = np.array([-forward[1], forward[0]])*side
        main_xy = np.asarray(main['center'], dtype=np.float64)[:2]
        origin = main_xy+normal*(edge_distance+.5)
        if any(np.linalg.norm(origin-xy) < 3. and
               normal[0]*direction[0]+normal[1]*direction[1] > .85
               for xy, direction in accepted_origins):
            summary['reason'] = 'duplicate_opening_of_accepted_branch'
            diagnostics['candidates'].append(summary); continue
        def height_at(xy):
            return .5*(_height(before, xy, sensor_height)+_height(after, xy, sensor_height))
        if _excluded(np.array([main_xy, origin]), polygons):
            summary['reason'] = 'opening_intersects_exclusion'
            diagnostics['candidates'].append(summary); continue
        center = np.r_[origin, float(height_at(origin))+sensor_height]
        surface, corner = local_query(center, min(18., max(settings.query_radius, edge_distance+2.)))
        connected, reason = _bridge(surface, main_xy, origin, height_at, settings, polygons)
        if not connected:
            summary['reason'] = reason
            diagnostics['candidates'].append(summary); continue
        directions = _directions(corner, origin, normal, height_at, settings)
        if not directions:
            summary['reason'] = 'no_same_layer_paired_corner_directions'
            diagnostics['candidates'].append(summary); continue
        for proposal in directions:
            selected, report = _trace(origin, proposal['forward'], height_at, local_query,
                                      analyze_section, refine_sequence, core, settings,
                                      polygons, chain_id, next_index, checkpoint)
            report.update({key: value for key, value in proposal.items() if key != 'forward'})
            summary['trials'].append(report)
            if selected:
                for record in selected:
                    record.update(branch_id=chain_id, source_main_chain=main.get('chain_id', 0),
                                  source_main_index=int(main.get('index', 0)), branch_side=summary['side'])
                accepted.extend(selected)
                next_index = max(r['index'] for r in selected)+1
                summary.update(accepted=True, branch_id=chain_id, reason='connected_same_layer_bilateral_branch',
                               accepted_sections=len(selected), accepted_length=report['accepted_length'])
                accepted_origins.append((origin, proposal['forward']))
                chain_id += 1
                diagnostics['accepted_branches'] += 1
                break
        if not summary['accepted']:
            summary['reason'] = 'all_direction_trials_rejected'
        diagnostics['candidates'].append(summary)
    diagnostics['accepted_sections'] = len(accepted)
    if not proposals:
        diagnostics['reason'] = 'no_bracketed_main_road_openings'
    checkpoint()
    return accepted, diagnostics
