"""Planar motion estimates from matched detection centers, independent of IDs.

No ROS or GPU imports. All supported classes use a Cartesian coordinated-turn
EKF with state [x, y, vx, vy, angular_velocity]. Angular velocity rotates the
velocity vector in both filtering and forecasting; its mean stays constant
between observations. Box orientation is never an input.
Noise values and quality thresholds are initial, unvalidated tuning parameters.
EKF covariance is a local model approximation, not a validated trajectory bound.
"""

from collections import deque
import math

import numpy as np


DEFAULTS = {
    'min_matches': 2,
    'min_span_sec': 0.1,
    'recent_window_sec': 1.5,
    'max_history_points': 32,
    'max_observation_gap_sec': 0.75,
    'max_coast_sec': 0.35,
    'max_source_age_sec': 0.0,  # Zero disables measurement-age rejection.
    'min_score': 0.2,
    'min_turn_matches': 5,
    'min_turn_span_sec': 1.0,
    'min_turn_speed_mps': 1.0,
    'min_turn_displacement_m': 1.0,
    'position_std_limit_m': 2.0,
    'velocity_std_limit_mps': 3.0,
    'yaw_rate_std_limit_rps': 0.35,
    'max_abs_yaw_rate_rps': 1.5,
    'max_forecast_position_std_m': 0.0,  # Zero disables forecast-uncertainty rejection.
    'position_variance': 0.25,
    'position_jump_margin_m': 1.5,
    'acceleration_noise_std': 2.0,
    'turn_acceleration_noise_std': 0.2,
    'innovation_gate_chi2': 9.21,
    'class_speed_limits': {'car': 40.0, 'truck': 40.0, 'bus': 40.0, 'motorcycle': 35.0,
                           'bicycle': 15.0, 'pedestrian': 4.5},
}


def validated_options(overrides=None):
    """Merge one node's nested motion configuration, rejecting invalid bounds."""
    overrides = {} if overrides is None else overrides
    if not isinstance(overrides, dict) or set(overrides) - set(DEFAULTS):
        raise ValueError('unknown or non-dictionary motion configuration')
    result = dict(DEFAULTS)
    result.update(overrides)
    speeds = dict(DEFAULTS['class_speed_limits'])
    speed_overrides = overrides.get('class_speed_limits', {})
    if not isinstance(speed_overrides, dict) or set(speed_overrides) - set(speeds):
        raise ValueError('invalid motion class_speed_limits')
    speeds.update(speed_overrides)
    result['class_speed_limits'] = speeds
    for name, value in result.items():
        if name == 'class_speed_limits':
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('invalid motion option: ' + name)
        if ((value < 0 if name in ('max_source_age_sec', 'max_forecast_position_std_m') else value <= 0) or
                (name == 'min_score' and value > 1)):
            raise ValueError('motion option out of range: ' + name)
    for name in ('min_matches', 'min_turn_matches', 'max_history_points'):
        if int(result[name]) != result[name]:
            raise ValueError('motion counts must be integers')
        result[name] = int(result[name])
    if not (2 <= result['min_matches'] <= result['min_turn_matches'] <=
            result['max_history_points'] <= 64):
        raise ValueError('motion history/count bounds are inconsistent')
    if not (0.1 <= result['min_span_sec'] <= result['min_turn_span_sec'] <=
            result['recent_window_sec'] <= 5.0):
        raise ValueError('motion observation windows are inconsistent')
    if result['max_coast_sec'] > result['max_observation_gap_sec']:
        raise ValueError('motion coast limit exceeds reacquisition gap')
    if result['max_observation_gap_sec'] > 5.0:
        raise ValueError('motion observation-gap bound cannot exceed five seconds')
    for name, value in speeds.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError('invalid speed limit for ' + name)
    return result


def checked_covariance(matrix):
    matrix = (matrix + matrix.T) * 0.5
    if not np.isfinite(matrix).all() or np.min(np.linalg.eigvalsh(matrix)) < -1e-7:
        raise FloatingPointError('invalid motion covariance')
    return matrix


def xy_sigma(covariance):
    return math.sqrt(max(0.0, float(np.linalg.eigvalsh(covariance[:2, :2])[-1])))


def linear_update(state, covariance, observation, matrix, noise, gate=None):
    innovation = observation - matrix.dot(state)
    residual_covariance = matrix.dot(covariance).dot(matrix.T) + noise
    nis = float(innovation.dot(np.linalg.solve(residual_covariance, innovation)))
    if not math.isfinite(nis) or (gate is not None and nis > gate):
        return None
    gain = np.linalg.solve(residual_covariance, matrix.dot(covariance)).T
    state = state + gain.dot(innovation)
    residual = np.eye(len(state)) - gain.dot(matrix)
    covariance = residual.dot(covariance).dot(residual.T) + gain.dot(noise).dot(gain.T)
    if not np.isfinite(state).all():
        raise FloatingPointError('nonfinite motion update')
    return state, checked_covariance(covariance)


def ct_transition(state, dt):
    """Exact Cartesian constant-turn mean and its analytic EKF Jacobian.

    Sinc/cosc series preserve the derivatives at zero angular velocity. No
    conversion to heading or division by speed is needed, including at rest.
    """
    x, y, vx, vy, omega = state
    turn = omega * dt
    sine, cosine = math.sin(turn), math.cos(turn)
    if abs(turn) < 1e-4:
        sinc = 1.0 - turn ** 2 / 6.0 + turn ** 4 / 120.0
        cosc = turn / 2.0 - turn ** 3 / 24.0 + turn ** 5 / 720.0
        sinc_derivative = -turn / 3.0 + turn ** 3 / 30.0 - turn ** 5 / 840.0
        cosc_derivative = 0.5 - turn ** 2 / 8.0 + turn ** 4 / 144.0
    else:
        sinc = sine / turn
        # Half-angle form avoids cancellation in 1 - cos(turn).
        one_minus_cosine = 2.0 * math.sin(turn * 0.5) ** 2
        cosc = one_minus_cosine / turn
        sinc_derivative = (turn * cosine - sine) / turn ** 2
        cosc_derivative = (turn * sine - one_minus_cosine) / turn ** 2
    a, b = dt * sinc, dt * cosc
    a_rate, b_rate = dt ** 2 * sinc_derivative, dt ** 2 * cosc_derivative
    new_vx, new_vy = cosine * vx - sine * vy, sine * vx + cosine * vy
    predicted = np.array([x + a * vx - b * vy, y + b * vx + a * vy,
                          new_vx, new_vy, omega])
    transition = np.eye(5)
    transition[:2, 2:4] = [[a, -b], [b, a]]
    transition[2:4, 2:4] = [[cosine, -sine], [sine, cosine]]
    transition[:2, 4] = [a_rate * vx - b_rate * vy, b_rate * vx + a_rate * vy]
    transition[2:4, 4] = [-dt * new_vy, dt * new_vx]
    if not np.isfinite(predicted).all() or not np.isfinite(transition).all():
        raise FloatingPointError('nonfinite coordinated-turn transition')
    return predicted, transition


def _ct_step(state, covariance, dt, options):
    """Exact mean/Jacobian with a PSD local process-noise approximation."""
    predicted, transition = ct_transition(state, dt)
    noise = np.zeros((5, 5))
    linear_variance = options['acceleration_noise_std'] ** 2
    for position, velocity in ((0, 2), (1, 3)):
        # Independent Cartesian white acceleration, integrated over the step.
        noise[position, position] = linear_variance * dt ** 3 / 3.0
        noise[position, velocity] = noise[velocity, position] = linear_variance * dt ** 2 / 2.0
        noise[velocity, velocity] = linear_variance * dt
    turn_variance = options['turn_acceleration_noise_std'] ** 2
    half_turn = state[4] * dt * 0.5
    c, s = math.cos(half_turn), math.sin(half_turn)
    midpoint_velocity = np.array([c * state[2] - s * state[3],
                                  s * state[2] + c * state[3]])
    normal_velocity = np.array([-midpoint_velocity[1], midpoint_velocity[0]])
    normal_outer = np.outer(normal_velocity, normal_velocity)
    # Angular-acceleration impulse response at frozen midpoint velocity:
    # [normal_velocity*t**2/2, normal_velocity*t, 1]. Integrating its outer
    # product gives a PSD Q including position/velocity/rate cross terms.
    noise[:2, :2] += normal_outer * turn_variance * dt ** 5 / 20.0
    noise[:2, 2:4] += normal_outer * turn_variance * dt ** 4 / 8.0
    noise[2:4, :2] = noise[:2, 2:4].T
    noise[:2, 4] = noise[4, :2] = normal_velocity * turn_variance * dt ** 3 / 6.0
    noise[2:4, 2:4] += normal_outer * turn_variance * dt ** 3 / 3.0
    noise[2:4, 4] = noise[4, 2:4] = normal_velocity * turn_variance * dt ** 2 / 2.0
    noise[4, 4] = turn_variance * dt
    covariance = transition.dot(covariance).dot(transition.T) + noise
    if not np.isfinite(predicted).all():
        raise FloatingPointError('nonfinite coordinated-turn prediction')
    return predicted, checked_covariance(covariance)


def ct_predict(state, covariance, dt, options):
    """Copy-only propagation through the full interval with at most 50 steps.

    Steps are <=0.1s for intervals up to 5s. Older inputs use coarser covariance
    linearization without rejecting or clamping elapsed time. The mean keeps the
    exact coordinated-turn and zero-rate limits; covariance remains approximate.
    """
    if not math.isfinite(dt) or dt < 0.0:
        raise ValueError('invalid coordinated-turn propagation interval')
    steps = 50 if dt > 5.0 else max(1, int(math.ceil(dt / 0.1)))
    interval = dt / steps
    predicted, predicted_covariance = state.copy(), covariance.copy()
    for _ in range(steps):
        predicted, predicted_covariance = _ct_step(predicted, predicted_covariance,
                                                  interval, options)
    return predicted, predicted_covariance


class MotionEstimator:
    def __init__(self, class_name, options=None):
        self.options = validated_options(options)
        self.class_name = class_name
        self.supported = class_name in self.options['class_speed_limits']
        self.samples = deque(maxlen=self.options['max_history_points'])
        self.last_observation_stamp = None
        self.ct = None
        self.needs_reinitialize = False
        self.reason = 'warming_up' if self.supported else 'unsupported_class'

    def invalidate_prediction(self, reason='input_timeout'):
        self.samples.clear()
        self.needs_reinitialize = True
        self.reason = str(reason)
        self.ct = None

    def _initialize(self, position, stamp, reason='warming_up'):
        variance = self.options['position_variance']
        speed_limit = self.options['class_speed_limits'][self.class_name]
        # Zero rate is an unobserved prior, not a measured straight direction.
        # Cartesian velocity/rate remain well-defined for stationary objects.
        self.ct = (np.r_[position, [0.0, 0.0, 0.0]],
                   np.diag([variance, variance, max(5.0, speed_limit) ** 2,
                            max(5.0, speed_limit) ** 2, 1.0]))
        self.samples.clear()
        self.samples.append((stamp, position.copy()))
        self.last_observation_stamp = stamp
        self.needs_reinitialize = False
        self.reason = reason

    def _recent(self, stamp):
        return [sample for sample in self.samples
                if 0.0 <= stamp - sample[0] <= self.options['recent_window_sec']]

    def _turn_observable(self, state, covariance, recent):
        """Advisory angular-rate confidence only; never a model/path switch."""
        if len(recent) < self.options['min_turn_matches']:
            return False
        span = recent[-1][0] - recent[0][0]
        displacement = float(np.linalg.norm(recent[-1][1] - recent[0][1]))
        speed = float(np.linalg.norm(state[2:4]))
        if (span < self.options['min_turn_span_sec'] or
                displacement < self.options['min_turn_displacement_m'] or
                speed < self.options['min_turn_speed_mps']):
            return False
        direction_gradient = np.array([-state[3], state[2]]) / speed ** 2
        variance = float(direction_gradient.dot(covariance[2:4, 2:4]).dot(direction_gradient))
        return math.isfinite(variance) and variance <= 0.25

    def observe(self, position_xy, stamp, score=1.0):
        """Consume a raw associated center; quality failures never alter its ID."""
        if not self.supported:
            return
        try:
            position = np.asarray(position_xy, dtype=float)
            if (position.shape != (2,) or not np.isfinite(position).all() or
                    not math.isfinite(stamp) or stamp <= 0 or not math.isfinite(score)):
                self.invalidate_prediction('invalid_motion_observation')
                return
            if not 0.0 <= score <= 1.0 or score < self.options['min_score']:
                self.invalidate_prediction('low_confidence')
                return
            if self.last_observation_stamp is None or self.needs_reinitialize:
                self._initialize(position, stamp)
                return
            dt = stamp - self.last_observation_stamp
            if dt <= 0:
                self.invalidate_prediction('nonmonotonic_motion_stamp')
                return
            if dt > self.options['max_observation_gap_sec']:
                self._initialize(position, stamp, 'reacquisition_warming_up')
                return
            speed_limit = self.options['class_speed_limits'][self.class_name]
            if (np.linalg.norm(position - self.samples[-1][1]) >
                    speed_limit * dt + self.options['position_jump_margin_m']):
                self.invalidate_prediction('motion_speed_outlier')
                return
            matrix = np.zeros((2, 5))
            matrix[:, :2] = np.eye(2)
            noise = np.eye(2) * self.options['position_variance']
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                predicted = ct_predict(*self.ct, dt, self.options)
                update = linear_update(*predicted, position, matrix, noise,
                                       self.options['innovation_gate_chi2'])
                if update is None:
                    self.invalidate_prediction('motion_innovation_outlier')
                    return
                if abs(update[0][4]) > self.options['max_abs_yaw_rate_rps']:
                    self.invalidate_prediction('estimated_yaw_rate_out_of_range')
                    return
                self.ct = update
                self.samples.append((stamp, position.copy()))
                while self.samples and stamp - self.samples[0][0] > self.options['recent_window_sec']:
                    self.samples.popleft()
                self.last_observation_stamp = stamp
                self.reason = 'ok'
        except (ValueError, OverflowError, FloatingPointError, np.linalg.LinAlgError):
            self.invalidate_prediction('motion_numerical_error')

    @staticmethod
    def _base_result(state_stamp, origin_stamp, last_stamp):
        return {'valid': False, 'reason': 'warming_up', 'model': 'unavailable',
                'motion_valid': False, 'yaw_rate_valid': False,
                'source_stamp': state_stamp, 'origin_stamp': origin_stamp,
                'last_observation_stamp': 0.0 if last_stamp is None else last_stamp,
                'velocity_xy': [0.0, 0.0], 'speed': 0.0, 'yaw_rate': 0.0,
                'speed_std': 1000.0, 'yaw_rate_std': 1000.0,
                'time_from_start': [], 'positions_xy': [], 'position_std': [],
                'future_position_std_m': [], 'source_age_sec': 0.0,
                'observation_age_sec': 0.0, 'recent_matches': 0, 'recent_span_sec': 0.0}

    def forecast(self, state_stamp, origin_stamp, horizon=3.0, step=0.1, yaw_rate_scale=1.0):
        """Return source-time motion plus a copy-only trajectory from origin time.

        Invalid forecasts have empty arrays. All scalar placeholders are finite.
        Stored state remains at the latest accepted raw observation timestamp.
        The ROS producer supplies a five-second horizon and yaw_rate_scale=0.5
        by default. Standalone helper defaults preserve existing callers.
        Source motion and delay compensation use the full estimated yaw rate;
        only the trajectory after origin_stamp uses the scaled rate.
        """
        finite_times = all(math.isfinite(t) and t > 0 for t in (state_stamp, origin_stamp))
        report_observation = (self.last_observation_stamp if finite_times and
                              self.last_observation_stamp is not None and
                              self.last_observation_stamp <= state_stamp else None)
        result = self._base_result(state_stamp if finite_times else 0.0,
                                   origin_stamp if finite_times else 0.0,
                                   report_observation)
        if not finite_times:
            result['reason'] = 'invalid_forecast_time'
            return result
        if (not math.isfinite(horizon) or not math.isfinite(step) or
                horizon <= 0 or horizon > 10.0 or step < 0.1 or
                not math.isclose(horizon / step, round(horizon / step), abs_tol=1e-7)):
            result['reason'] = 'invalid_forecast_sampling'
            return result
        if (isinstance(yaw_rate_scale, bool) or not isinstance(yaw_rate_scale, (int, float)) or
                not math.isfinite(yaw_rate_scale) or not 0.0 < yaw_rate_scale <= 1.0):
            result['reason'] = 'invalid_forecast_yaw_rate_scale'
            return result
        if not self.supported or self.ct is None or self.needs_reinitialize:
            result['reason'] = self.reason
            return result
        result['source_age_sec'] = origin_stamp - state_stamp
        result['observation_age_sec'] = origin_stamp - self.last_observation_stamp
        coast = state_stamp - self.last_observation_stamp
        if coast < -1e-6 or result['source_age_sec'] < -1e-6:
            result['reason'] = 'future_forecast_source'
            return result
        recent = self._recent(state_stamp)
        result['recent_matches'] = len(recent)
        result['recent_span_sec'] = recent[-1][0] - recent[0][0] if len(recent) > 1 else 0.0
        if coast > self.options['max_coast_sec']:
            result['reason'] = 'coasting_too_long'
            return result
        if (len(recent) < self.options['min_matches'] or
                result['recent_span_sec'] + 1e-6 < self.options['min_span_sec']):
            result['reason'] = self.reason if self.reason != 'ok' else 'warming_up'
            return result
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                source, source_covariance = ct_predict(*self.ct, max(0.0, coast), self.options)
                velocity, velocity_covariance = source[2:4], source_covariance[2:4, 2:4]
                model = 'constant_turn_rate_ekf'
                observable = self._turn_observable(source, source_covariance, recent)
                yaw_rate = float(source[4])
                yaw_rate_std = math.sqrt(max(0.0, float(source_covariance[4, 4])))
                yaw_rate_valid = (observable and yaw_rate_std <= self.options['yaw_rate_std_limit_rps'] and
                                  abs(yaw_rate) <= self.options['max_abs_yaw_rate_rps'])
                speed = float(np.linalg.norm(velocity))
                velocity_std = xy_sigma(velocity_covariance)
                speed_std = (math.sqrt(max(0.0, float(velocity.dot(velocity_covariance).dot(velocity) / speed ** 2)))
                             if speed > 1e-6 else velocity_std)
                result.update(model=model, velocity_xy=velocity.tolist(), speed=speed,
                              speed_std=speed_std, yaw_rate=yaw_rate,
                              yaw_rate_std=yaw_rate_std)
                if speed > self.options['class_speed_limits'][self.class_name]:
                    result['reason'] = 'estimated_speed_out_of_range'
                    return result
                if abs(yaw_rate) > self.options['max_abs_yaw_rate_rps']:
                    result['reason'] = 'estimated_yaw_rate_out_of_range'
                    return result
                if (xy_sigma(source_covariance) > self.options['position_std_limit_m'] or
                        velocity_std > self.options['velocity_std_limit_mps']):
                    result['reason'] = 'motion_uncertainty'
                    return result
                result['motion_valid'] = True
                result['yaw_rate_valid'] = yaw_rate_valid
                age_limit = self.options['max_source_age_sec']
                if age_limit > 0.0 and (result['source_age_sec'] > age_limit or
                                        result['observation_age_sec'] > age_limit):
                    result['reason'] = 'measurement_too_old_for_forecast'
                    return result
                # At most 100 propagation steps for a ten-second line.
                # Every matrix is a local copy; even requesting a forecast twice
                # cannot advance or otherwise change the measurement filter.
                # Rate confidence is metadata only. Preserve full-rate delay
                # compensation to avoid moving the trajectory's initial point.
                future, future_covariance = ct_predict(source, source_covariance,
                                                       max(0.0, result['source_age_sec']), self.options)
                # Future-only rate scaling, with the corresponding covariance
                # transform S P S^T, S=diag(1,1,1,1,scale). Filter/source metadata
                # and all qualification gates above remain untouched.
                future[4] *= yaw_rate_scale
                future_covariance[4, :] *= yaw_rate_scale
                future_covariance[:, 4] *= yaw_rate_scale
                forecast_options = dict(self.options)
                forecast_options['turn_acceleration_noise_std'] *= yaw_rate_scale
                positions, uncertainties = [], []
                times = [index * step for index in range(int(round(horizon / step)) + 1)]
                for index in range(len(times)):
                    if index:
                        future, future_covariance = ct_predict(future, future_covariance, step, forecast_options)
                    uncertainty = xy_sigma(future_covariance)
                    if not math.isfinite(uncertainty):
                        raise FloatingPointError('nonfinite forecast uncertainty')
                    uncertainty_limit = self.options['max_forecast_position_std_m']
                    if uncertainty_limit > 0.0 and uncertainty > uncertainty_limit:
                        result['reason'] = 'forecast_uncertainty'
                        return result
                    positions.append(future[:2].tolist())
                    uncertainties.append(uncertainty)
                result.update(valid=True, reason='ok', time_from_start=times,
                              positions_xy=positions, position_std=uncertainties,
                              future_position_std_m=uncertainties.copy())
                return result
        except (ValueError, OverflowError, FloatingPointError, np.linalg.LinAlgError):
            # Forecast errors must not change filter state or destroy the ID.
            result.update(valid=False, reason='forecast_numerical_error', motion_valid=False,
                          yaw_rate_valid=False, velocity_xy=[0.0, 0.0], speed=0.0,
                          yaw_rate=0.0, speed_std=1000.0, yaw_rate_std=1000.0)
            return result
