"""Bounded, ROS-independent, synchronized collision geometry.

The paired-axle trail construction in ``_AxleTrail`` is a Python adaptation of
the vehicle's local ``karcher_local_planner/include/karcher_local_planner/
axle_path.hpp``. Its source package declares its license as TODO; this local
adaptation does not assert a new license for that source. No planner code is
imported, changed, or executed here. The independent time/route and collision
helpers below are specific to this observational monitor.

Front-axle translation follows a polyline, while body yaw follows both axles.
Obstacle centers and ego poses are compared at the SAME absolute time. A
rotating footprint is conservatively enclosed over each synchronized interval;
reported TTC is that interval's lower bound, not an exact contact time.
"""

import bisect
import math


class GeometryError(ValueError):
    """Inputs cannot support a bounded, meaningful collision assessment."""


DEFAULTS = {
    'vehicle_length_m': 3.35,
    'vehicle_width_m': 1.35,
    'wheelbase_m': 2.9,
    'front_margin_m': 0.4,
    'back_margin_m': 0.0,
    'side_margin_m': 0.05,
    'axle_tolerance_m': 0.15,
    'sample_dt_sec': 0.1,
    'max_spatial_step_m': 0.1,
    'max_path_points': 2000,
    'max_samples': 4096,
    'max_motion_steps': 12000,
    'max_path_join_distance_m': 2.0,
    'max_path_join_heading_rad': 0.8,
    'path_join_lookahead_m': 0.5,
    'max_ego_heading_step_rad': 0.2,
    'max_speed_mps': 30.0,
}


def _number(value, name):
    if isinstance(value, bool):
        raise GeometryError(name + ': boolean is not a number')
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        raise GeometryError(name + ': invalid number')
    if not math.isfinite(result):
        raise GeometryError(name + ': nonfinite number')
    return result


def validate_options(overrides=None):
    """Validate geometry-only options; reject misspelled/unknown keys."""
    options = dict(DEFAULTS)
    if overrides:
        unknown = set(overrides).difference(options)
        if unknown:
            raise GeometryError('unknown geometry options: ' + ', '.join(sorted(unknown)))
        options.update(overrides)
    integer_limits = {'max_path_points': (2, 20000),
                      'max_samples': (2, 20000),
                      'max_motion_steps': (2, 200000)}
    nonnegative = {'front_margin_m', 'back_margin_m', 'side_margin_m'}
    for key, value in options.items():
        value = _number(value, key)
        if key in integer_limits:
            lo, hi = integer_limits[key]
            if value != int(value) or not lo <= value <= hi:
                raise GeometryError(key + ': invalid integer budget')
            options[key] = int(value)
        elif value < 0.0 or (value == 0.0 and key not in nonnegative):
            raise GeometryError(key + ': invalid nonpositive value')
        elif value > 10000.0:
            raise GeometryError(key + ': excessive geometry magnitude')
        else:
            options[key] = value
    if options['vehicle_length_m'] < options['wheelbase_m']:
        raise GeometryError('vehicle length must cover wheelbase')
    if options['max_spatial_step_m'] > 0.15:
        raise GeometryError('paired-axle spatial step must be <= 0.15 m')
    if options['sample_dt_sec'] > 0.1:
        raise GeometryError('sample_dt_sec must be <= 0.1 s')
    if options['max_ego_heading_step_rad'] > 0.2:
        raise GeometryError('paired-axle heading step must be <= 0.2 rad')
    if options['max_path_join_heading_rad'] >= math.pi / 2:
        raise GeometryError('path join must face forwards')
    if options['axle_tolerance_m'] >= options['wheelbase_m']:
        raise GeometryError('axle tolerance must be smaller than wheelbase')
    return options


def _xy(point, name):
    try:
        if len(point) != 2:
            raise GeometryError(name + ': expected two coordinates')
        result = (_number(point[0], name + '.x'), _number(point[1], name + '.y'))
        # Allows local coordinates and terrestrial projected map coordinates,
        # while preventing finite-but-enormous inputs overflowing dot products.
        if max(abs(result[0]), abs(result[1])) > 1e8:
            raise GeometryError(name + ': excessive coordinate magnitude')
        return result
    except TypeError:
        raise GeometryError(name + ': expected two coordinates')


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _lerp(a, b, fraction):
    return (a[0] + fraction * (b[0] - a[0]),
            a[1] + fraction * (b[1] - a[1]))


def _project(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 <= 1e-16:
        return a, 0.0
    u = max(0.0, min(1.0, ((point[0] - a[0]) * dx +
                         (point[1] - a[1]) * dy) / length2))
    return _lerp(a, b, u), u


class _AxleTrail:
    """Keep a continuous rear-axle branch at the configured wheelbase."""

    def __init__(self, rear, front, options):
        self.options = options
        self.wheelbase = options['wheelbase_m']
        length = _distance(rear, front)
        if length <= 1e-9 or abs(length - self.wheelbase) > options['axle_tolerance_m']:
            raise GeometryError('invalid measured axle separation')
        rear = _lerp(front, rear, self.wheelbase / length)
        self.trail = [(rear, 0.0), (front, self.wheelbase)]
        self.rear_s = 0.0
        self.pose = (front[0], front[1], math.atan2(front[1] - rear[1], front[0] - rear[0]))

    def advance(self, front):
        step = _distance(front, self.trail[-1][0])
        if step <= 1e-10:
            return self.pose
        if step > self.options['max_spatial_step_m'] + 1e-7:
            raise GeometryError('axle trail spatial budget exceeded')
        self.trail.append((front, self.trail[-1][1] + step))
        rear = None
        rear_s = None
        for j in range(len(self.trail) - 1, 0, -1):
            (a, sa), (b, sb) = self.trail[j - 1], self.trail[j]
            if sb + 1e-7 < self.rear_s or self.trail[-1][1] - sa > 6.0 * self.wheelbase:
                break
            vx, vy = b[0] - a[0], b[1] - a[1]
            dx, dy = a[0] - front[0], a[1] - front[1]
            aa = vx * vx + vy * vy
            bb = 2.0 * (dx * vx + dy * vy)
            cc = dx * dx + dy * dy - self.wheelbase * self.wheelbase
            discriminant = bb * bb - 4.0 * aa * cc
            if aa < 1e-16 or discriminant < -1e-9:
                continue
            square = math.sqrt(max(0.0, discriminant))
            for u in ((-bb + square) / (2.0 * aa), (-bb - square) / (2.0 * aa)):
                if -1e-7 <= u <= 1.0 + 1e-7:
                    u = max(0.0, min(1.0, u))
                    progress = sa + u * (sb - sa)
                    if progress + 1e-7 >= self.rear_s:
                        rear, rear_s = _lerp(a, b, u), progress
                        break
            if rear is not None:
                break
        if rear is None:
            raise GeometryError('no continuous rear axle association')
        yaw = math.atan2(front[1] - rear[1], front[0] - rear[0])
        if abs(_wrap(yaw - self.pose[2])) > self.options['max_ego_heading_step_rad']:
            raise GeometryError('discontinuous paired-axle body heading')
        self.rear_s = rear_s
        self.pose = (front[0], front[1], yaw)
        while len(self.trail) > 2 and self.trail[1][1] < self.rear_s - 0.01:
            del self.trail[0]
        if len(self.trail) > self.options['max_motion_steps']:
            raise GeometryError('axle history budget exceeded')
        return self.pose


def _connected_route(path_xy, front, yaw, options):
    """Select an unambiguous forward branch and retain the actual front pose."""
    if len(path_xy) > options['max_path_points']:
        raise GeometryError('path point budget exceeded')
    path = []
    for index, point in enumerate(path_xy):
        point = _xy(point, 'path[%d]' % index)
        if not path or _distance(point, path[-1]) > 1e-7:
            path.append(point)
    if len(path) < 2:
        raise GeometryError('path has fewer than two distinct points')
    cumulative = [0.0]
    candidates = []
    for i in range(len(path) - 1):
        a, b = path[i], path[i + 1]
        length = _distance(a, b)
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        point, u = _project(front, a, b)
        distance = _distance(front, point)
        if (distance <= options['max_path_join_distance_m'] and
                abs(_wrap(heading - yaw)) <= options['max_path_join_heading_rad']):
            candidates.append((distance, cumulative[-1] + u * length, i, point))
        cumulative.append(cumulative[-1] + length)
    if not candidates:
        raise GeometryError('no nearby forward-compatible path branch')
    candidates.sort()
    distance, projected_s, index, projected = candidates[0]
    # Similar-distance candidates far apart in route progress imply a loop or
    # crossing whose active branch cannot be resolved from this snapshot.
    for candidate in candidates[1:]:
        if (candidate[0] <= distance + 0.15 and
                abs(candidate[1] - projected_s) > 2.0 * options['wheelbase_m']):
            raise GeometryError('ambiguous nearby path branches')
    if distance <= 1e-5:
        target_s = projected_s
    else:
        target_s = min(cumulative[-1], projected_s + max(
            options['path_join_lookahead_m'], 2.0 * distance))
    target_index = min(len(path) - 2, bisect.bisect_right(cumulative, target_s) - 1)
    target = _lerp(path[target_index], path[target_index + 1],
                   (target_s - cumulative[target_index]) /
                   (cumulative[target_index + 1] - cumulative[target_index]))
    join_length = _distance(front, target)
    if join_length > options['max_path_join_distance_m']:
        raise GeometryError('path connector exceeds distance limit')
    if join_length > 1e-7:
        join_yaw = math.atan2(target[1] - front[1], target[0] - front[0])
        tangent = math.atan2(path[target_index + 1][1] - path[target_index][1],
                             path[target_index + 1][0] - path[target_index][0])
        if (abs(_wrap(join_yaw - yaw)) > options['max_path_join_heading_rad'] or
                abs(_wrap(tangent - join_yaw)) > options['max_path_join_heading_rad']):
            raise GeometryError('path connector has incompatible heading')
    route = [front]
    for point in [target] + path[target_index + 1:]:
        if _distance(point, route[-1]) > 1e-7:
            route.append(point)
    if len(route) < 2:
        raise GeometryError('active path ends at measured front axle')
    return route


def ego_trajectory(path_xy, rear_xy, front_xy, speed_mps, pose_stamp,
                   start_stamp, horizon_sec, options=None):
    """Forecast a front-axle-referenced body from measured paired-axle pose.

    The full pose age is advanced first at constant measured speed. Spatial
    integration samples (including path corners) are retained, so collision
    interpolation cannot cut across an omitted bend. Path exhaustion truncates
    coverage; it never creates a stationary or straight extrapolated tail.
    """
    options = validate_options(options)
    rear, front = _xy(rear_xy, 'rear'), _xy(front_xy, 'front')
    speed = _number(speed_mps, 'speed_mps')
    pose_stamp = _number(pose_stamp, 'pose_stamp')
    start_stamp = _number(start_stamp, 'start_stamp')
    horizon = _number(horizon_sec, 'horizon_sec')
    if speed < 0.0 or speed > options['max_speed_mps']:
        raise GeometryError('reverse or implausible ego speed')
    if horizon <= 0.0 or horizon > 30.0:
        raise GeometryError('invalid forecast horizon')
    age = start_stamp - pose_stamp
    if age < -1e-6:
        raise GeometryError('ego pose is newer than comparison origin')
    age = max(0.0, age)
    axle = _AxleTrail(rear, front, options)
    if speed == 0.0:
        count = int(math.ceil(horizon / options['sample_dt_sec']))
        if count + 1 > options['max_samples']:
            raise GeometryError('stationary ego sample budget exceeded')
        samples = [(min(i * options['sample_dt_sec'], horizon),) + axle.pose
                   for i in range(count + 1)]
        return {'samples': samples, 'horizon_sec': horizon,
                'requested_horizon_sec': horizon, 'truncated': False, 'reason': 'stationary'}
    route = _connected_route(path_xy, front, axle.pose[2], options)
    samples = [(0.0,) + axle.pose] if age <= 1e-9 else []
    total_time, index, steps = 0.0, 1, 0
    end_time = age + horizon
    while total_time < end_time - 1e-9 and index < len(route):
        position = axle.pose[:2]
        remaining = _distance(position, route[index])
        if remaining <= 1e-9:
            index += 1
            continue
        duration = min(options['sample_dt_sec'],
                       options['max_spatial_step_m'] / speed,
                       remaining / speed, end_time - total_time)
        if total_time < age - 1e-9:
            duration = min(duration, age - total_time)
        steps += 1
        if steps > options['max_motion_steps']:
            raise GeometryError('ego motion integration budget exceeded')
        if duration <= 0.0 or not math.isfinite(duration):
            raise GeometryError('nonprogressing ego integration')
        axle.advance(_lerp(position, route[index], min(1.0, speed * duration / remaining)))
        total_time += duration
        if total_time >= age - 1e-9:
            relative = max(0.0, min(horizon, total_time - age))
            if samples and relative <= samples[-1][0] + 1e-10:
                samples[-1] = (relative,) + axle.pose
            else:
                samples.append((relative,) + axle.pose)
            if len(samples) > options['max_samples']:
                raise GeometryError('ego trajectory sample budget exceeded')
    if not samples or samples[0][0] > 1e-6:
        raise GeometryError('path exhausted before comparison origin')
    available = max(0.0, min(horizon, total_time - age))
    truncated = available < horizon - 1e-6
    return {'samples': samples, 'horizon_sec': available,
            'requested_horizon_sec': horizon, 'truncated': truncated,
            'reason': 'path_exhausted' if truncated else 'constant_speed_path'}


def _interpolate(times, values, stamp, heading=False):
    if stamp < times[0] - 1e-7 or stamp > times[-1] + 1e-7:
        raise GeometryError('interpolation would extrapolate')
    if len(times) == 1 or stamp <= times[0]:
        return values[0]
    if stamp >= times[-1]:
        return values[-1]
    index = bisect.bisect_right(times, stamp) - 1
    fraction = (stamp - times[index]) / (times[index + 1] - times[index])
    a, b = values[index], values[index + 1]
    point = _lerp(a, b, fraction)
    if heading:
        return point + (_wrap(a[2] + fraction * _wrap(b[2] - a[2])),)
    return point


def _body_point(obstacle, ego, reference_yaw):
    dx, dy = obstacle[0] - ego[0], obstacle[1] - ego[1]
    c, s = math.cos(reference_yaw), math.sin(reference_yaw)
    return (c * dx + s * dy, -s * dx + c * dy)


def _segment_rectangle_distance(a, b, left, right, bottom, top):
    """Minimum segment/rectangle distance and a representative segment fraction."""
    lo, hi = 0.0, 1.0
    intersects = True
    for origin, delta, low, high in ((a[0], b[0] - a[0], left, right),
                                    (a[1], b[1] - a[1], bottom, top)):
        if abs(delta) < 1e-14:
            if origin < low or origin > high:
                intersects = False
                break
        else:
            enter, leave = (low - origin) / delta, (high - origin) / delta
            if enter > leave:
                enter, leave = leave, enter
            lo, hi = max(lo, enter), min(hi, leave)
            if lo > hi:
                intersects = False
                break
    if intersects:
        return 0.0, lo
    candidates = []
    for point, fraction in ((a, 0.0), (b, 1.0)):
        closest = (max(left, min(right, point[0])), max(bottom, min(top, point[1])))
        candidates.append((_distance(point, closest), fraction))
    for corner in ((left, bottom), (left, top), (right, bottom), (right, top)):
        point, fraction = _project(corner, a, b)
        candidates.append((_distance(point, corner), fraction))
    return min(candidates)


def check_prediction(ego, absolute_times, positions_xy, radius, start_stamp, options=None):
    """Assess synchronized circle/body overlap without extending either forecast.

    ``radius`` already includes the obstacle half-diagonal, requested margins,
    and any uncertainty envelope. Missing coverage is explicitly incomplete.
    TTC for a swept-interval hit is the conservative lower bound of that
    interval; ``collision_xy`` is a representative obstacle-center position.
    """
    options = validate_options(options)
    radius = _number(radius, 'obstacle radius')
    start_stamp = _number(start_stamp, 'start_stamp')
    if radius < 0.0 or radius > 10000.0:
        raise GeometryError('invalid obstacle radius')
    samples = ego.get('samples', [])
    if not samples or len(samples) > options['max_samples']:
        raise GeometryError('invalid ego sample count')
    ego_times, ego_values = [], []
    for sample in samples:
        if len(sample) != 4:
            raise GeometryError('invalid ego sample shape')
        t, x, y, yaw = (_number(value, 'ego sample') for value in sample)
        _xy((x, y), 'ego sample')
        if t < -1e-6 or t > 30.0 + 1e-6:
            raise GeometryError('invalid ego sample time')
        if ego_times and t <= ego_times[-1]:
            raise GeometryError('ego samples are not strictly chronological')
        if ego_values and abs(_wrap(yaw - ego_values[-1][2])) > options['max_ego_heading_step_rad'] + 1e-7:
            raise GeometryError('ego samples have discontinuous body heading')
        ego_times.append(t)
        ego_values.append((x, y, yaw))
    if abs(ego_times[0]) > 1e-6:
        raise GeometryError('ego samples do not begin at comparison origin')
    ego_horizon = _number(ego.get('horizon_sec'), 'ego horizon')
    if ego_horizon < 0.0 or abs(ego_horizon - ego_times[-1]) > 1e-6:
        raise GeometryError('ego horizon does not match sample coverage')
    requested = _number(ego.get('requested_horizon_sec', ego_horizon), 'requested horizon')
    if requested < ego_horizon - 1e-6:
        raise GeometryError('requested horizon is shorter than ego coverage')
    if (len(absolute_times) != len(positions_xy) or not absolute_times or
            len(absolute_times) > options['max_samples']):
        raise GeometryError('invalid prediction sample count')
    times = [_number(_number(t, 'prediction time') - start_stamp,
                     'relative prediction time') for t in absolute_times]
    points = [_xy(point, 'prediction point') for point in positions_xy]
    if any(times[i + 1] <= times[i] for i in range(len(times) - 1)):
        raise GeometryError('prediction samples are not strictly chronological')
    if any(times[i + 1] - times[i] > 30.0 for i in range(len(times) - 1)):
        raise GeometryError('prediction interpolation interval exceeds 30 seconds')
    begin, end = max(0.0, times[0]), min(ego_horizon, times[-1])
    complete = (times[0] <= 1e-6 and times[-1] >= requested - 1e-6 and
                ego_horizon >= requested - 1e-6 and not ego.get('truncated', False))
    result = {'collision': False, 'earliest_ttc_sec': None, 'collision_xy': None,
              'checked_horizon_sec': max(0.0, end - begin),
              'checked_start_sec': max(0.0, begin), 'checked_end_sec': max(0.0, end),
              'coverage_complete': complete, 'reason': 'clear' if complete else 'partial_coverage',
              'ttc_is_interval_lower_bound': True}
    if end < begin - 1e-7:
        result.update(coverage_complete=False, reason='prediction_has_no_time_overlap')
        return result
    end = max(begin, end)
    events = sorted(set([begin, end] + [t for t in ego_times if begin < t < end] +
                        [t for t in times if begin < t < end]))
    if len(events) > 2 * options['max_samples'] + 2:
        raise GeometryError('collision interval budget exceeded')
    front = (options['vehicle_length_m'] - options['wheelbase_m']) / 2.0 + options['front_margin_m']
    back = (options['vehicle_length_m'] + options['wheelbase_m']) / 2.0 + options['back_margin_m']
    halfwidth = options['vehicle_width_m'] / 2.0 + options['side_margin_m']
    body_radius = math.hypot(max(front, back), halfwidth)
    ego_a = _interpolate(ego_times, ego_values, begin, True)
    obs_a = _interpolate(times, points, begin)
    initial = _body_point(obs_a, ego_a, ego_a[2])
    distance, unused = _segment_rectangle_distance(initial, initial, -back, front, -halfwidth, halfwidth)
    if distance <= radius + 1e-9:
        result.update(collision=True, earliest_ttc_sec=begin, collision_xy=list(obs_a),
                      reason='overlap_at_interval_start')
        return result
    for t0, t1 in zip(events, events[1:]):
        ego_a = _interpolate(ego_times, ego_values, t0, True)
        ego_b = _interpolate(ego_times, ego_values, t1, True)
        obs_a = _interpolate(times, points, t0)
        obs_b = _interpolate(times, points, t1)
        relative_a = _body_point(obs_a, ego_a, ego_a[2])
        relative_b = _body_point(obs_b, ego_b, ego_a[2])
        turn = abs(_wrap(ego_b[2] - ego_a[2]))
        rotation_bound = 2.0 * body_radius * math.sin(min(math.pi, turn) / 2.0)
        distance, fraction = _segment_rectangle_distance(
            relative_a, relative_b, -back, front, -halfwidth, halfwidth)
        if distance <= radius + rotation_bound + 1e-9:
            result.update(collision=True, earliest_ttc_sec=t0,
                          collision_xy=list(_lerp(obs_a, obs_b, fraction)),
                          reason='conservative_synchronized_interval_overlap')
            return result
    return result
