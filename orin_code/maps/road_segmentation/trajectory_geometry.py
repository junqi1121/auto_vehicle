"""Complete measured road floors along a supplied trajectory, without I/O.

The trajectory provides connected floor seeds, never an XYZ prism label.
Confirmed input sections are immutable anchors. New sections are lower
confidence and still require the caller to test every original point's height.
"""

import copy
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CompletionConfig:
    max_cross_slope: float = .12
    step_height: float = .06
    max_curb_height: float = .30
    prediction_tolerance: float = .045
    max_lateral_hole: float = .60
    max_obstacle_hole: float = .60
    max_width: float = 20.
    open_half_width: float = 10.
    min_width: float = 1.
    neighbor_arc: float = 15.
    neighbor_heading_deg: float = 25.
    neighbor_floor_arc: float = 8.
    continuity_arc: float = 8.
    continuity_cluster_tolerance: float = .85
    continuity_min_support: int = 3
    continuity_spike_threshold: float = 2.5
    continuity_edge_allowance: float = .8
    min_central_bins: int = 3
    min_support: int = 5
    max_roughness: float = .06


def _cfg(config):
    if isinstance(config, CompletionConfig):
        return config
    return CompletionConfig(**({} if config is None else dict(config)))


def _finite(value):
    return value is not None and np.isfinite(value)


def _arrays(record):
    for key in ('center', 'forward', 'lateral', 'profile_u', 'profile_z',
                'profile_roughness', 'plane'):
        if key in record:
            record[key] = np.asarray(record[key], dtype=float).copy()
    record['profile_support'] = np.asarray(record.get('profile_support',
        np.zeros(len(record['profile_u']))), dtype=float)
    if 'lateral' not in record:
        record['lateral'] = np.array([-record['forward'][1], record['forward'][0]])
    return record


def _line(u, z, x, cfg):
    """Small robust local line; avoid extrapolating a spurious road crown."""
    good = np.isfinite(z)
    uu, zz = u[good], z[good]
    if not len(uu):
        return float('nan'), 0.
    if len(uu) < 3 or np.ptp(uu) < .3:
        return float(np.median(zz)), 0.
    slopes = []
    for i in range(len(uu)):
        for j in range(i + 1, len(uu)):
            if abs(uu[j] - uu[i]) >= .25:
                slopes.append((zz[j] - zz[i]) / (uu[j] - uu[i]))
    slope = float(np.clip(np.median(slopes) if slopes else 0.,
                          -cfg.max_cross_slope, cfg.max_cross_slope))
    intercept = float(np.median(zz - slope * uu))
    return intercept + slope * x, slope


def _repair(record, cfg):
    u, z = record['profile_u'], record['profile_z'].copy()
    n = record['profile_support']
    repaired = np.zeros(len(u), dtype=bool)
    # A tiny low-return mode must not displace a well-sampled pavement stripe.
    for i in range(1, len(u) - 1):
        if not np.isfinite(z[i-1:i+2]).all():
            continue
        expected = .5 * (z[i-1] + z[i+1])
        neighbors_agree = abs(z[i+1]-z[i-1]) <= .025 + cfg.max_cross_slope*(u[i+1]-u[i-1])
        if (neighbors_agree and z[i] < expected - .10 and
                n[i] < .35 * min(n[i-1], n[i+1])):
            z[i] = expected; repaired[i] = True
    # A short missing strip can be interpolated only between matching floors.
    spacing = float(np.median(np.diff(u)))
    i = 0
    while i < len(z):
        if np.isfinite(z[i]):
            i += 1; continue
        start = i
        while i < len(z) and not np.isfinite(z[i]):
            i += 1
        if (start == 0 or i == len(z) or
                (i-start)*spacing > cfg.max_lateral_hole + 1e-7):
            continue
        if abs(z[i]-z[start-1]) > .025 + cfg.max_cross_slope*(u[i]-u[start-1]):
            continue
        before = np.arange(max(0, start-5), start)
        after = np.arange(i, min(len(u), i+5))
        predicted_right, _ = _line(u[before], z[before], u[i], cfg)
        predicted_left, _ = _line(u[after], z[after], u[start-1], cfg)
        if (abs(z[i]-predicted_right) >= cfg.step_height or
                abs(z[start-1]-predicted_left) >= cfg.step_height):
            continue
        z[start:i] = np.interp(u[start:i], u[[start-1, i]], z[[start-1, i]])
        repaired[start:i] = True
    record['profile_z'] = z
    record['profile_repaired'] = repaired


def _walk(record, sign, cfg):
    u, z = record['profile_u'], record['profile_z']
    spacing = float(np.median(np.diff(u)))
    center = np.flatnonzero((np.abs(u) <= .51) & np.isfinite(z))
    indices = np.flatnonzero(u > .51) if sign > 0 else np.flatnonzero(u < -.51)[::-1]
    accepted = list(center)
    last = int(center[np.argmax(sign*u[center])])
    reason = 'open_measured_floor'
    barrier = False
    obstacle = False
    k = 0
    while k < len(indices):
        i = int(indices[k])
        history = np.asarray([j for j in accepted if abs(u[j]-u[last]) <= .85])
        prediction, slope = _line(u[history], z[history], u[i], cfg)
        if not np.isfinite(z[i]):
            reason = 'missing_surface'; break
        error = float(z[i]-prediction)
        immediate = float(sign*(z[i]-z[last]) / max(abs(u[i]-u[last]), .001))
        if error >= cfg.step_height:
            # A >30 cm object can be skipped only if measured ground reappears
            # within the configured short span. A curb-scale rise is never skipped.
            bridged = False
            if error > cfg.max_curb_height:
                obstacle = True
                for ahead in range(k+1, len(indices)):
                    j = int(indices[ahead])
                    if abs(u[j]-u[i]) > cfg.max_obstacle_hole + 1e-7:
                        break
                    if not np.isfinite(z[j]):
                        continue
                    predicted_j, _ = _line(u[history], z[history], u[j], cfg)
                    if abs(z[j]-predicted_j) <= cfg.prediction_tolerance:
                        for q in indices[k:ahead]:
                            z[q], _ = _line(u[history], z[history], u[q], cfg)
                            record['profile_repaired'][q] = True
                            accepted.append(int(q))
                        accepted.append(j); last = j; k = ahead+1
                        bridged = True; break
            if bridged:
                continue
            if error <= cfg.max_curb_height:
                reason = 'raised_step'; barrier = True
            else:
                reason = 'object_occlusion'
            break
        if error < -.10 or abs(immediate) > .40:
            reason = 'surface_drop_or_discontinuity'; break
        # A sustained slope beyond the road envelope must not climb a ramp
        # onto a sidewalk merely because its height rises gradually.
        if len(history) >= 3 and error > cfg.prediction_tolerance:
            # A 4--6 cm predictor residual can be rough pavement or a change
            # in camber. It is not a measured six-centimetre raised curb.
            reason = 'slope_discontinuity'; barrier = False; break
        accepted.append(i); last = i; k += 1
    bound = float(u[last] + sign*spacing/2.)
    return {'bound': bound, 'source': reason, 'hard': barrier,
            'obstacle': obstacle, 'accepted': accepted}


def _neighbors(records, index, cfg):
    current = records[index]
    out = []
    for j, other in enumerate(records):
        if j == index or not other.get('_usable', False):
            continue
        if other.get('chain_id', 0) != current.get('chain_id', 0):
            continue
        distance = abs(float(other.get('s', j))-float(current.get('s', index)))
        if distance > cfg.neighbor_arc:
            continue
        if np.dot(current['forward'], other['forward']) < math.cos(math.radians(cfg.neighbor_heading_deg)):
            continue
        out.append((distance, j, other))
    return sorted(out, key=lambda value: value[0])


def _project_bound(current, other, side):
    key = 'road_' + side
    if not _finite(other.get(key)):
        return float('nan')
    xy = other['center'][:2] + other['lateral'] * float(other[key])
    return float(np.dot(xy-current['center'][:2], current['lateral']))


def _neighbor_floor(current, others, u, cfg):
    xy = current['center'][:2] + current['lateral']*u
    values = []
    for distance, _, other in others:
        if distance > cfg.neighbor_floor_arc:
            continue
        delta = xy-other['center'][:2]
        v = float(np.dot(delta, other['lateral']))
        if not float(other['road_right'])+.1 <= v <= float(other['road_left'])-.1:
            continue
        h = float(np.interp(v, other['profile_u'], other['profile_z']))
        if not np.isfinite(h):
            continue
        s = float(np.dot(delta, other['forward']))
        # Align the nearby cross-section at the known central road surface;
        # do not extrapolate a single global Z plane across long sloped roads.
        origin_delta = current['center'][:2]-other['center'][:2]
        origin_u = float(np.dot(origin_delta, other['lateral']))
        origin_z = float(np.interp(origin_u, other['profile_u'], other['profile_z']))
        origin_s = float(np.dot(origin_delta, other['forward']))
        if not np.isfinite(origin_z):
            continue
        values.append(h + other['plane'][0]*s + current['plane'][2] -
                      (origin_z + other['plane'][0]*origin_s))
    return float(np.median(values)) if len(values) >= 2 else float('nan')


def _stable_edge_cluster(values, cfg):
    """Find repeated neighboring edge estimates, not an isolated width."""
    best = None
    for pivot, _, _ in values:
        group = [value for value in values
                 if abs(value[0]-pivot) <= cfg.continuity_cluster_tolerance]
        if len(group) < cfg.continuity_min_support:
            continue
        distances = [value[1] for value in group]
        if max(distances)-min(distances) < 2.-1e-7:
            continue
        score = (len(group), -float(np.median(distances)))
        if best is None or score > best[0]:
            best = (score, group)
    if best is None:
        return None
    group = best[1]
    return {'bound': float(np.median([v[0] for v in group])),
            'distance': float(np.median([v[1] for v in group])),
            'indices': [int(v[2]) for v in group]}


def _cap_unsupported_width_spikes(records, cfg, guard_callback=None):
    """Conservatively cap short outward excursions between stable road edges.

    This creates an explicitly estimated extent, not a claimed physical curb.
    It never expands a corridor, changes an old confirmed section, or applies
    to the traversed plaza/passage tags. A sustained wide road is unchanged.
    """
    source = copy.deepcopy(records)
    cosine = math.cos(math.radians(cfg.neighbor_heading_deg))
    for i, current in enumerate(records):
        if guard_callback is not None:
            guard_callback()
        if (not current.get('valid') or current.get('_locked') or
                current.get('previously_excluded') or
                current.get('scene_exclusion_before_completion')):
            continue
        for side, sign in (('left', 1.), ('right', -1.)):
            groups = {'before': [], 'after': []}
            for j, other in enumerate(source):
                if i == j or not other.get('valid'):
                    continue
                if current.get('chain_id', 0) != other.get('chain_id', 0):
                    continue
                delta_s = float(other.get('s', j))-float(current.get('s', i))
                if not 0.5 <= abs(delta_s) <= cfg.continuity_arc:
                    continue
                if np.dot(current['forward'], other['forward']) < cosine:
                    continue
                projected = sign*_project_bound(current, other, side)
                if np.isfinite(projected) and projected >= .4:
                    groups['before' if delta_s < 0 else 'after'].append(
                        (projected, abs(delta_s), other.get('index', j)))
            before = _stable_edge_cluster(groups['before'], cfg)
            after = _stable_edge_cluster(groups['after'], cfg)
            if before is None or after is None:
                continue
            separation = before['distance']+after['distance']
            allowed_change = min(3., 1.+.25*separation)
            if abs(before['bound']-after['bound']) > allowed_change:
                continue
            expected = ((after['distance']*before['bound'] +
                         before['distance']*after['bound']) / separation)
            extent = sign*float(current['road_'+side])
            if extent <= max(before['bound'], after['bound'])+cfg.continuity_spike_threshold:
                continue
            cap = expected+cfg.continuity_edge_allowance
            if cap >= extent:
                continue
            original_source = current['boundary_sources'][side]
            current['road_'+side] = sign*cap
            current['boundary_sources'][side] = 'bounded_neighbor_continuity_prior'
            current.setdefault('boundary_prior', {})[side] = {
                'previous_bound': sign*extent, 'previous_source': original_source,
                'estimated_bound': sign*cap, 'before': before, 'after': after,
                'note': 'estimated extent; trimmed floor is uncertain, not confirmed non-road'}
            current['confidence'] = min(float(current.get('confidence', .5)), .54)
        current['road_width'] = float(current['road_left']-current['road_right'])


def complete_sections(records, config=None, guard_callback=None):
    """Return new section records, retaining original confirmed sections.

    Old exclusion flags become scene tags in this explicitly trajectory-guided
    mode. Broad flat spaces traversed by the trajectory may be included, with
    finite lateral extent recorded as a prior rather than a detected road edge.
    """
    cfg = _cfg(config)
    result = []
    for original in records:
        if guard_callback is not None:
            guard_callback()
        record = _arrays(copy.deepcopy(original))
        locked = bool(original.get('valid', False))
        record['_locked'] = locked
        record['_usable'] = False
        record['trajectory_guided'] = not locked
        if locked:
            record['_usable'] = True
            record['completion_source'] = 'preserved_confirmed_geometry'
            record['boundary_sources'] = {'left': 'preserved', 'right': 'preserved'}
            record['profile_repaired'] = np.zeros(len(record['profile_u']), dtype=bool)
            result.append(record); continue
        record['scene_exclusion_before_completion'] = bool(record.get('excluded', False))
        record['excluded'] = False
        record['valid'] = False
        record['confidence'] = 0.
        record['completion_source'] = 'unconfirmed_central_floor'
        record['boundary_sources'] = {}
        if not np.isfinite(record['plane']).all():
            result.append(record); continue
        _repair(record, cfg)
        # A majority of good central bins does not justify adopting the other
        # central bins as road. Mapping ghosts or an object may form a dense
        # second layer even while the central plane is fitted correctly. Keep
        # that layer unknown rather than using its own height to label it blue.
        central_band = np.abs(record['profile_u']) <= .51
        expected_central = record['plane'][1]*record['profile_u']+record['plane'][2]
        central_outliers = np.zeros(len(record['profile_u']), dtype=bool)
        measured = central_band & np.isfinite(record['profile_z'])
        central_outliers[measured] = np.abs(
            record['profile_z'][measured]-expected_central[measured]) > .10
        record['central_outlier_rejected'] = central_outliers
        record['profile_z'][central_outliers] = np.nan
        finite = np.isfinite(record['profile_z'])
        central_error = np.full(len(record['profile_u']), np.inf)
        central_error[finite] = np.abs(record['profile_z'][finite] -
            (record['plane'][1]*record['profile_u'][finite]+record['plane'][2]))
        central = ((np.abs(record['profile_u']) <= .51) & finite &
                   (central_error <= .10) &
                   (record['profile_support'] >= cfg.min_support) &
                   ~record['profile_repaired'])
        if int(central.sum()) < cfg.min_central_bins:
            record['reason'] = 'trajectory_central_floor_insufficient'
            result.append(record); continue
        record['_walk'] = {'left': _walk(record, 1., cfg),
                           'right': _walk(record, -1., cfg)}
        record['road_left'] = record['_walk']['left']['bound']
        record['road_right'] = record['_walk']['right']['bound']
        record['_usable'] = True
        result.append(record)
    # Freeze direct measurements before applying neighborhood priors, so
    # inferred boundaries cannot recursively amplify one another.
    direct = copy.deepcopy(result)
    for index, record in enumerate(result):
        if guard_callback is not None:
            guard_callback()
        if record['_locked'] or not record['_usable']:
            continue
        neighbors = _neighbors(direct, index, cfg)
        for side, sign in (('left', 1.), ('right', -1.)):
            walk = record['_walk'][side]
            bound = float(walk['bound'])
            source = walk['source']
            priors = []
            for _, _, other in neighbors:
                if other['_locked'] or other.get('_walk', {}).get(side, {}).get('hard', False):
                    p = _project_bound(record, other, side)
                    if np.isfinite(p) and sign*p >= .5:
                        priors.append(p)
            prior = float(np.median(priors)) if len(priors) >= 3 else sign*cfg.open_half_width
            if walk['hard']:
                # The local measured edge always wins over extrapolated edges.
                pass
            elif source == 'open_measured_floor':
                bound = sign*min(sign*bound, sign*prior, cfg.max_width-.5)
                source = 'bound_by_neighbor_prior' if len(priors) >= 3 else 'bound_by_open_space_prior'
            elif sign*prior > sign*bound + .1:
                # Extend an occluded edge only where an independently observed
                # nearby floor predicts the surface and existing measured data
                # do not show a curb-scale raised platform.
                u, z = record['profile_u'], record['profile_z']
                candidates = np.flatnonzero((sign*u > sign*bound) & (sign*u < sign*prior))
                candidates = candidates if sign > 0 else candidates[::-1]
                for j in candidates:
                    expected = _neighbor_floor(record, neighbors, float(u[j]), cfg)
                    if not np.isfinite(expected):
                        break
                    if np.isfinite(z[j]):
                        delta = float(z[j]-expected)
                        if cfg.step_height <= delta <= cfg.max_curb_height:
                            source = 'raised_step'; break
                        if abs(delta) > cfg.max_curb_height or delta < -.1:
                            z[j] = expected; record['profile_repaired'][j] = True
                        elif abs(delta) > cfg.prediction_tolerance:
                            break
                    else:
                        z[j] = expected; record['profile_repaired'][j] = True
                    bound = float(u[j]+sign*.1)
                    source = 'neighbor_floor_across_occlusion'
            record['road_'+side] = bound
            record['boundary_sources'][side] = source
        width = float(record['road_left']-record['road_right'])
        if width > cfg.max_width:
            excess = width-cfg.max_width
            # Retain a close observed curb and clip the more distant open side.
            if abs(record['road_left']) >= abs(record['road_right']):
                record['road_left'] -= excess
                record['boundary_sources']['left'] += '_width_capped'
            else:
                record['road_right'] += excess
                record['boundary_sources']['right'] += '_width_capped'
            width = cfg.max_width
        record['road_width'] = width
        record['valid'] = bool(width >= cfg.min_width-1e-7)
        record['observed'] = True
        record['interpolated'] = False
        record['completion_source'] = 'trajectory_connected_measured_floor'
        record['reason'] = ('trajectory_floor_confirmed' if record['valid'] else
                            'trajectory_floor_too_narrow')
        hard_count = sum(record['_walk'][side]['hard'] for side in ('left', 'right'))
        record['confidence'] = min(.7, .50+.08*hard_count)
        record['left_valid'] = record['_walk']['left']['hard']
        record['right_valid'] = record['_walk']['right']['hard']
        record['observed_floor_bins'] = int(np.count_nonzero(
            np.isfinite(record['profile_z']) &
            (record['profile_u'] >= record['road_right']) &
            (record['profile_u'] <= record['road_left']) &
            ~record['profile_repaired']))
    _cap_unsupported_width_spikes(result, cfg, guard_callback)
    for record in result:
        for key in ('_locked', '_usable', '_walk'):
            record.pop(key, None)
    if guard_callback is not None:
        guard_callback()
    return result
