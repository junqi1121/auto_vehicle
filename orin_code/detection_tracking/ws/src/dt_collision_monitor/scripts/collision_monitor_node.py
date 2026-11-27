#!/usr/bin/env python3
"""Read-only trajectory collision observer. Starting this file starts ONE node.

Application outputs are /dt/collision_warning and /dt/collision_state. No controller, planner,
parameter-server writes, inference, or upstream reconfiguration are performed.
"""

from collections import OrderedDict, deque
import json
import math
import threading
import time

import rospy
import tf2_ros
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from dt_msgs.msg import Prediction3DArray, TrackedObjectArray
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Header, Int8, String

from dt_collision_monitor.geometry import (validate_options, ego_trajectory,
                                            check_prediction)


def frame_name(value):
    result = str(value).lstrip('/')
    if not result or any(c.isspace() for c in result):
        raise ValueError('invalid_frame')
    return result


def finite(values):
    return all(math.isfinite(float(v)) for v in values)


def transform_parts(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    values = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
    if not finite(values):
        raise ValueError('nonfinite_tf')
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('invalid_tf_quaternion')
    x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
    rotation = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    return rotation, (t.x, t.y, t.z)


IDENTITY = (((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)), (0., 0., 0.))


def mapped_point(parts, point):
    rotation, translation = parts
    values = (point.x, point.y, point.z)
    if not finite(values):
        raise ValueError('nonfinite_position')
    return tuple(sum(rotation[i][j]*values[j] for j in range(3)) + translation[i]
                 for i in range(3))


class CollisionMonitor:
    def __init__(self):
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.geometry = validate_options(rospy.get_param('~geometry', {}))
        self.frequency = self.number('frequency_hz', 5., .5, 10.)
        self.horizon = self.number('horizon_sec', 5., .2, 10.)
        self.stop_ttc = self.number('stop_ttc_sec', 2., .05, self.horizon)
        self.slow_ttc = self.number('slow_ttc_sec', 3.5, self.stop_ttc, self.horizon)
        if self.stop_ttc >= self.slow_ttc:
            raise ValueError('stop_ttc_sec must be less than slow_ttc_sec')
        self.minimum_horizon = self.number('minimum_horizon_sec', .2, .05, self.horizon)
        self.input_timeout = self.number('input_timeout_sec', 1., .1, 5.)
        self.path_timeout = self.number('path_timeout_sec', 1., .1, 5.)
        self.odom_timeout = self.number('odom_timeout_sec', 1., .1, 5.)
        self.future_tolerance = self.number('future_tolerance_sec', .15, 0., .5)
        self.tf_timeout = self.number('tf_timeout_sec', .02, 0., .1)
        self.max_tf_age = self.number('max_tf_age_sec', .5, .01, 1.)
        self.tf_jump_translation = self.number('tf_jump_translation_m', 2., .01, 10.)
        self.tf_jump_yaw = self.number('tf_jump_yaw_rad', .35, .01, 1.)
        self.max_speed = self.number('max_speed_mps', 10., .1, 30.)
        self.max_yaw_rate = self.number('max_yaw_rate_rps', 1.5, .01, 3.)
        self.reverse_tolerance = self.number('reverse_tolerance_mps', .05, 0., .2)
        self.lateral_tolerance = self.number('max_lateral_speed_mps', .5, .01, 2.)
        self.max_tracks = self.count('max_tracks', 128, 1, 256)
        self.max_points = self.count('max_prediction_points', 128, 2, 128)
        self.cache_size = self.count('cache_size', 8, 2, 32)
        self.max_evaluation_ms = self.number('max_evaluation_ms', 150., 5., 500.)
        self.obstacle_margin = self.number('obstacle_margin_m', .2, 0., 2.)
        self.world = frame_name(rospy.get_param('~evaluation_frame', 'odom'))
        self.rear_frame = frame_name(rospy.get_param('~rear_frame', 'base_link'))
        self.front_frame = frame_name(rospy.get_param('~front_frame', 'front_link'))
        self.odom_child = frame_name(rospy.get_param('~odom_child_frame', 'base_link'))
        if self.world in (self.rear_frame, self.front_frame):
            raise ValueError('evaluation_frame must be a fixed frame')
        self.tracks, self.predictions = OrderedDict(), OrderedDict()
        self.statuses = deque(maxlen=self.cache_size)
        self.latest_keys = {}
        self.repeated = set()
        self.input_errors = {}
        self.path = self.odom = None
        self.status_counter = None
        self.last_ros_time = None
        self.last_clock_advance_wall = time.monotonic()
        self.invalidation_generation = 0
        self.path_invalidation_generation = 0
        self.previous_transforms = {}
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        for topic in ('/dt/collision_warning', '/dt/collision_state'):
            if rospy.resolve_name(topic) != topic:
                raise ValueError('collision outputs may not be remapped')
        self.publisher = rospy.Publisher('/dt/collision_warning', DiagnosticArray,
                                         queue_size=1, latch=False)
        self.state_publisher = rospy.Publisher('/dt/collision_state', Int8,
                                               queue_size=1, latch=False)
        self.subscribers = [
            rospy.Subscriber(rospy.get_param('~tracks_topic', '/dt/tracks'),
                             TrackedObjectArray, self.track_callback, queue_size=1,
                             buff_size=2**20, tcp_nodelay=True),
            rospy.Subscriber(rospy.get_param('~predictions_topic', '/dt/predictions'),
                             Prediction3DArray, self.prediction_callback, queue_size=1,
                             buff_size=2**20, tcp_nodelay=True),
            rospy.Subscriber(rospy.get_param('~tracker_status_topic', '/dt/tracks/status'),
                             String, self.status_callback, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber(rospy.get_param('~path_topic', '/path_tracker/planning/active_path'),
                             Path, self.path_callback, queue_size=1, buff_size=2**20,
                             tcp_nodelay=True),
            rospy.Subscriber(rospy.get_param('~odom_topic', '/odom'), Odometry,
                             self.odom_callback, queue_size=1, tcp_nodelay=True),
        ]
        rospy.on_shutdown(self.stop.set)
        self.worker = threading.Thread(target=self.loop, name='dt_collision_observer', daemon=True)
        self.worker.start()

    @staticmethod
    def number(name, default, low, high):
        raw = rospy.get_param('~'+name, default)
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise ValueError(name+' must be numeric')
        value = float(raw)
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(name+' out of bounds')
        return value

    @classmethod
    def count(cls, name, default, low, high):
        value = cls.number(name, default, low, high)
        if int(value) != value:
            raise ValueError(name+' must be an integer')
        return int(value)

    @staticmethod
    def key(message):
        stamp = message.header.stamp.to_nsec()
        if stamp <= 0:
            raise ValueError('zero_source_timestamp')
        return stamp, frame_name(message.header.frame_id)

    def invalidate(self, name, reason):
        with self.lock:
            # An unavailable route selects measured-motion prediction instead;
            # repeated empty route messages must not cancel those assessments.
            if name == 'path':
                self.path_invalidation_generation += 1
            else:
                self.invalidation_generation += 1
            self.input_errors[name] = str(reason)
            if name == 'tracks':
                self.tracks.clear()
            elif name == 'predictions':
                self.predictions.clear()
            elif name == 'status':
                self.statuses.clear()
            elif name == 'path':
                self.path = None
            elif name == 'odom':
                self.odom = None

    def cache_array(self, name, message, count):
        key = self.key(message)
        if count > self.max_tracks:
            raise ValueError('object_budget_exceeded')
        with self.lock:
            previous = self.latest_keys.get(name)
            if previous is not None and key[0] < previous[0]:
                self.invalidation_generation += 1
                self.tracks.clear(); self.predictions.clear(); self.statuses.clear()
                self.latest_keys.clear(); self.repeated.clear()
                raise ValueError('backward_source_timestamp')
            if previous is not None and key[1] != previous[1]:
                self.invalidation_generation += 1
                self.tracks.clear(); self.predictions.clear(); self.statuses.clear()
                self.latest_keys.clear(); self.repeated.clear()
            # Watchdog emits empty arrays carrying the old source stamp. Never
            # let those refresh a healthy-empty scene, even before status arrives.
            if previous == key:
                self.invalidation_generation += 1
                self.repeated.add(name)
            else:
                self.repeated.discard(name)
            self.latest_keys[name] = key
            cache = self.tracks if name == 'tracks' else self.predictions
            cache[key] = (message, time.monotonic())
            cache.move_to_end(key)
            while len(cache) > self.cache_size:
                cache.popitem(last=False)
            self.input_errors.pop(name, None)

    def track_callback(self, message):
        try:
            self.cache_array('tracks', message, len(message.objects))
        except (ValueError, TypeError, OverflowError) as error:
            self.invalidate('tracks', error)

    def prediction_callback(self, message):
        try:
            if any(len(p.positions) > self.max_points or
                   len(p.position_std) > self.max_points or
                   len(p.time_from_start) > self.max_points for p in message.predictions):
                raise ValueError('prediction_point_budget_exceeded')
            self.cache_array('predictions', message, len(message.predictions))
        except (ValueError, TypeError, OverflowError) as error:
            self.invalidate('predictions', error)

    def status_callback(self, message):
        try:
            if len(message.data) > 262144:
                raise ValueError('status_budget_exceeded')
            data = json.loads(message.data)
            if (not isinstance(data, dict) or data.get('component') != 'dt_tracking' or
                    not isinstance(data.get('stale'), bool)):
                raise ValueError('invalid_tracker_status')
            stamp = data.get('last_detection_stamp')
            if isinstance(stamp, bool) or not isinstance(stamp, (float, int)) or not finite([stamp]):
                raise ValueError('invalid_status_timestamp')
            counter = data.get('counters', {}).get('messages')
            if type(counter) is not int or counter < 0:
                raise ValueError('invalid_status_counter')
            with self.lock:
                if self.status_counter is not None and counter < self.status_counter:
                    self.invalidation_generation += 1
                    self.tracks.clear(); self.predictions.clear(); self.statuses.clear()
                    self.latest_keys.clear(); self.repeated.clear()
                if data['stale']:
                    self.invalidation_generation += 1
                self.status_counter = counter
                self.statuses.append((data, time.monotonic()))
                self.input_errors.pop('status', None)
        except (ValueError, TypeError, AttributeError, OverflowError) as error:
            self.invalidate('status', error)

    def path_callback(self, message):
        try:
            self.key(message)
            if len(message.poses) < 2:
                raise ValueError('active_path_empty_or_too_short')
            if len(message.poses) > self.geometry['max_path_points']:
                raise ValueError('path_point_budget_exceeded')
            with self.lock:
                if self.path is not None:
                    previous = self.key(self.path[0])
                    current = self.key(message)
                    if current[0] < previous[0] or current[1] != previous[1]:
                        self.path_invalidation_generation += 1
                self.path = (message, time.monotonic())
                self.input_errors.pop('path', None)
        except (ValueError, TypeError, OverflowError) as error:
            self.invalidate('path', error)

    def odom_callback(self, message):
        try:
            self.key(message)
            self.odom_speed(message)
            with self.lock:
                if self.odom is not None:
                    previous = self.key(self.odom[0])
                    current = self.key(message)
                    if current[0] < previous[0] or current[1] != previous[1]:
                        self.invalidation_generation += 1
                self.odom = (message, time.monotonic())
                self.input_errors.pop('odom', None)
        except (ValueError, TypeError, OverflowError) as error:
            self.invalidate('odom', error)

    def reset_inputs(self):
        with self.lock:
            self.invalidation_generation += 1
            self.tracks.clear(); self.predictions.clear(); self.statuses.clear()
            self.latest_keys.clear(); self.repeated.clear(); self.input_errors.clear()
            self.path = self.odom = None
            self.status_counter = None
        self.previous_transforms.clear()

    def snapshot(self, now, wall):
        with self.lock:
            critical_errors = {k: v for k, v in self.input_errors.items() if k != 'path'}
            if critical_errors:
                raise ValueError('invalid_inputs: '+json.dumps(critical_errors, sort_keys=True))
            if self.repeated:
                raise ValueError('nonadvancing_source_or_watchdog_clear')
            if not self.statuses:
                raise ValueError('waiting_for_tracker_status')
            latest_status, status_wall = self.statuses[-1]
            if wall-status_wall > self.input_timeout or latest_status['stale']:
                raise ValueError('tracker_stale_or_status_timeout')
            common = set(self.tracks).intersection(self.predictions)
            if not common:
                raise ValueError('waiting_for_matched_tracks_and_predictions')
            key = max(common, key=lambda k: k[0])
            tracks, track_wall = self.tracks[key]
            predictions, prediction_wall = self.predictions[key]
            if max(wall-track_wall, wall-prediction_wall) > self.input_timeout:
                raise ValueError('track_or_prediction_delivery_timeout')
            if key[0]*1e-9 > now+self.future_tolerance:
                raise ValueError('future_source_timestamp')
            statuses = [s for s, w in self.statuses if wall-w <= self.input_timeout and
                        not s['stale'] and abs(s['last_detection_stamp']-key[0]*1e-9) <= 1e-6 and
                        s.get('published_tracks') == len(tracks.objects) and
                        s.get('valid_predictions') == sum(bool(p.valid) for p in predictions.predictions)]
            if not statuses:
                raise ValueError('waiting_for_matching_healthy_status')
            partial = []
            if any(self.latest_keys.get(name) != key for name in ('tracks', 'predictions')):
                partial.append('newer_source_waiting_for_pair')
            if latest_status['last_detection_stamp'] > key[0]*1e-9+1e-6:
                partial.append('newer_status_waiting_for_pair')
            if self.odom is None:
                raise ValueError('waiting_for_odometry')
            return (tracks, predictions, self.path, self.odom, partial,
                    self.input_errors.get('path', 'active_path_unavailable'),
                    self.path_invalidation_generation)

    def check_received(self, item, now, wall, timeout, label):
        message, received = item
        age = now-message.header.stamp.to_sec()
        if wall-received > timeout or age > timeout or age < -self.future_tolerance:
            raise ValueError(label+'_stale_or_future')
        return message

    def tf_snapshot(self, frames, now):
        frames = set(frames)-{self.world}
        latest = {}
        for frame in frames:
            transform = self.tf_buffer.lookup_transform(self.world, frame, rospy.Time(0),
                                                         rospy.Duration(self.tf_timeout))
            stamp = transform.header.stamp.to_sec()
            if stamp > 0 and (now-stamp > self.max_tf_age or stamp-now > self.future_tolerance):
                raise ValueError('stale_or_future_tf: '+frame)
            latest[frame] = stamp
        pose_stamp = min([now]+[s for s in latest.values() if s > 0])
        parts = {self.world: IDENTITY}
        for frame in frames:
            transform = self.tf_buffer.lookup_transform(self.world, frame,
                         rospy.Time.from_sec(pose_stamp), rospy.Duration(self.tf_timeout))
            parts[frame] = transform_parts(transform)
        return pose_stamp, parts

    def observe_alignment(self, frame, parts, stamp):
        if frame == self.world:
            return
        rotation, translation = parts
        yaw = math.atan2(rotation[1][0], rotation[0][0])
        previous = self.previous_transforms.get(frame)
        self.previous_transforms[frame] = (translation, yaw, stamp)
        if previous is not None:
            old_translation, old_yaw, old_stamp = previous
            dyaw = abs(math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw)))
            distance = math.hypot(translation[0]-old_translation[0], translation[1]-old_translation[1])
            if stamp < old_stamp-1e-6 or distance > self.tf_jump_translation or dyaw > self.tf_jump_yaw:
                self.reset_inputs()
                raise ValueError('fixed_frame_alignment_jump')

    def odom_speed(self, odom):
        if frame_name(odom.child_frame_id) != self.odom_child:
            raise ValueError('unsupported_odom_twist_frame')
        velocity = odom.twist.twist.linear
        if not finite([velocity.x, velocity.y, velocity.z]):
            raise ValueError('nonfinite_odometry_velocity')
        if abs(velocity.y) > self.lateral_tolerance:
            raise ValueError('excessive_lateral_velocity')
        speed = math.hypot(velocity.x, velocity.y)
        if speed > self.max_speed:
            raise ValueError('ego_speed_out_of_range')
        yaw_rate = odom.twist.twist.angular.z
        if not finite([yaw_rate]) or abs(yaw_rate) > self.max_yaw_rate:
            raise ValueError('ego_yaw_rate_out_of_range')
        return speed

    def measured_motion_trajectory(self, odom, transforms, pose_stamp, now, horizon):
        """Constant body-twist trajectory, independent of planner/mode state.

        Integrate the measured rear-frame velocity/yaw rate and rotate the
        measured front-axle lever arm. The returned footprint reference remains
        front_link, matching the existing swept-occupancy geometry. Signed
        velocity supports manual reversing as well as forward motion.
        """
        if self.odom_child != self.rear_frame:
            raise ValueError('motion_fallback_requires_rear_frame_twist')
        rear_rotation, rear = transforms[self.rear_frame]
        front = transforms[self.front_frame][1]
        arm_x, arm_y = front[0]-rear[0], front[1]-rear[1]
        axle_length = math.hypot(arm_x, arm_y)
        if abs(axle_length-self.geometry['wheelbase_m']) > self.geometry['axle_tolerance_m']:
            raise ValueError('invalid_measured_axle_separation')
        body_yaw = math.atan2(arm_y, arm_x)
        vx, vy = odom.twist.twist.linear.x, odom.twist.twist.linear.y
        omega = odom.twist.twist.angular.z
        ux = rear_rotation[0][0]*vx + rear_rotation[0][1]*vy
        uy = rear_rotation[1][0]*vx + rear_rotation[1][1]*vy
        speed_bound = math.hypot(ux, uy)+abs(omega)*axle_length
        dt = min(self.geometry['sample_dt_sec'],
                 self.geometry['max_spatial_step_m']/max(speed_bound, 1e-9),
                 self.geometry['max_ego_heading_step_rad']/max(abs(omega), 1e-9))
        count = int(math.ceil(horizon/dt))
        if count+1 > self.geometry['max_samples']:
            raise ValueError('measured_motion_sample_budget_exceeded')
        age = now-pose_stamp
        if age < -1e-6:
            raise ValueError('ego_pose_is_in_future')
        samples = []
        for index in range(count+1):
            offset = horizon*index/count
            elapsed = max(0., age)+offset
            turn = omega*elapsed
            sine, cosine = math.sin(turn), math.cos(turn)
            if abs(turn) < 1e-4:
                a = elapsed*(1.-turn*turn/6.+turn**4/120.)
                b = elapsed*(turn/2.-turn**3/24.+turn**5/720.)
            else:
                a = sine/omega
                b = 2.*math.sin(turn*.5)**2/omega
            x = rear[0]+a*ux-b*uy+cosine*arm_x-sine*arm_y
            y = rear[1]+b*ux+a*uy+sine*arm_x+cosine*arm_y
            yaw = math.atan2(math.sin(body_yaw+turn), math.cos(body_yaw+turn))
            if not finite([x, y, yaw]):
                raise ValueError('nonfinite_measured_motion_trajectory')
            samples.append((offset, x, y, yaw))
        return {'samples': samples, 'horizon_sec': horizon,
                'requested_horizon_sec': horizon, 'truncated': False,
                'reason': 'constant_measured_body_twist'}

    def evaluate(self, now, wall):
        started = time.monotonic()
        (tracks, predictions, path_item, odom_item, incomplete,
         path_problem, path_generation) = self.snapshot(now, wall)
        odom = self.check_received(odom_item, now, wall, self.odom_timeout, 'odometry')
        speed = self.odom_speed(odom)
        source_frame = frame_name(tracks.header.frame_id)
        origin, duration = predictions.forecast_start.to_sec(), predictions.horizon.to_sec()
        if not finite([origin, duration]) or origin <= 0 or not 0 < duration <= 10.000001:
            raise ValueError('invalid_forecast_origin_or_horizon')
        if origin > now+self.future_tolerance:
            raise ValueError('future_forecast_origin')
        horizon = min(self.horizon, origin+duration-now)
        if horizon < self.minimum_horizon:
            raise ValueError('forecast_time_coverage_exhausted')
        pose_stamp, transforms = self.tf_snapshot(
            (source_frame, self.rear_frame, self.front_frame), now)
        self.observe_alignment(source_frame, transforms[source_frame], pose_stamp)
        rear = transforms[self.rear_frame][1][:2]
        front = transforms[self.front_frame][1][:2]
        ego = None
        if path_item is not None:
            try:
                path = self.check_received(path_item, now, wall, self.path_timeout, 'active_path')
                if len(path.poses) < 2:
                    raise ValueError('active_path_empty_or_too_short')
                if odom.twist.twist.linear.x < -self.reverse_tolerance:
                    raise ValueError('reversing_use_measured_motion')
                path_frame = frame_name(path.header.frame_id)
                if path_frame not in transforms:
                    transform = self.tf_buffer.lookup_transform(self.world, path_frame,
                            rospy.Time.from_sec(pose_stamp), rospy.Duration(self.tf_timeout))
                    transforms[path_frame] = transform_parts(transform)
                self.observe_alignment(path_frame, transforms[path_frame], pose_stamp)
                path_xy = []
                for pose in path.poses:
                    if pose.header.frame_id and frame_name(pose.header.frame_id) != path_frame:
                        raise ValueError('mixed_path_frames')
                    path_xy.append(mapped_point(transforms[path_frame], pose.pose.position)[:2])
                ego = ego_trajectory(path_xy, rear, front, speed, pose_stamp, now, horizon, self.geometry)
            except (ValueError, TypeError, OverflowError, tf2_ros.TransformException) as error:
                if str(error) == 'fixed_frame_alignment_jump':
                    raise
                path_problem = str(error)
        path_source = 'active_path' if ego is not None else 'measured_motion'
        if ego is None:
            ego = self.measured_motion_trajectory(odom, transforms, pose_stamp, now, horizon)
        if ego['truncated']:
            incomplete.append('ego_path_truncated: '+ego['reason'])
        track_ids = [obj.id for obj in tracks.objects]
        prediction_ids = [prediction.id for prediction in predictions.predictions]
        if len(set(track_ids)) != len(track_ids) or len(set(prediction_ids)) != len(prediction_ids):
            raise ValueError('duplicate_object_ids')
        if set(track_ids) != set(prediction_ids):
            incomplete.append('track_prediction_ids_mismatch')
        by_id = {p.id: p for p in predictions.predictions}
        collisions, checked, unqualified = [], 0, []
        max_sigma, checked_horizon = 0., ego['horizon_sec']
        for obj in tracks.objects:
            if not obj.confirmed:
                continue
            if (time.monotonic()-started)*1000. > self.max_evaluation_ms:
                incomplete.append('evaluation_budget_exceeded')
                break
            prediction = by_id.get(obj.id)
            try:
                if prediction is None:
                    raise ValueError('missing_prediction')
                if obj.class_name != prediction.class_name or obj.class_id != prediction.class_id:
                    raise ValueError('class_mismatch')
                if not prediction.valid or not prediction.motion_valid:
                    raise ValueError('prediction_unavailable: '+prediction.reason)
                dimensions = (obj.dimensions.x, obj.dimensions.y, obj.dimensions.z)
                if not finite(dimensions) or any(d <= 0 or d > 40 for d in dimensions):
                    raise ValueError('invalid_dimensions')
                offsets = [t.to_sec() for t in prediction.time_from_start]
                sigmas = list(prediction.position_std)
                if (not 2 <= len(offsets) <= self.max_points or
                        len(offsets) != len(prediction.positions) or len(offsets) != len(sigmas) or
                        not finite(offsets+sigmas) or any(s < 0 for s in sigmas) or
                        abs(offsets[0]) > 1e-6 or abs(offsets[-1]-duration) > 1e-6 or
                        any(b <= a or b-a > .100001 for a, b in zip(offsets, offsets[1:]))):
                    raise ValueError('invalid_prediction_samples')
                points = [mapped_point(transforms[source_frame], p)[:2] for p in prediction.positions]
                radius = math.hypot(dimensions[0], dimensions[1])*.5+self.obstacle_margin
                result = check_prediction(ego, [origin+t for t in offsets], points,
                                          radius, now, self.geometry)
                checked += 1
                max_sigma = max(max_sigma, max(sigmas))
                checked_horizon = min(checked_horizon, result['checked_horizon_sec'])
                if not prediction.yaw_rate_valid:
                    unqualified.append(obj.id)
                if not result['coverage_complete']:
                    incomplete.append('id=%d: %s' % (obj.id, result['reason']))
                if result['collision']:
                    collisions.append({'id': obj.id, 'class_name': obj.class_name,
                                       'ttc_sec': result['earliest_ttc_sec'],
                                       'collision_xy': result['collision_xy']})
            except (ValueError, TypeError, OverflowError) as error:
                incomplete.append('id=%d: %s' % (obj.id, error))
        elapsed = (time.monotonic()-started)*1000.
        if elapsed > self.max_evaluation_ms:
            incomplete.append('evaluation_budget_exceeded')
        collisions.sort(key=lambda c: c['ttc_sec'])
        state = 'collision' if collisions else ('unknown' if incomplete else 'clear')
        return {'state': state, 'reason': ('predicted_occupancy_intersection' if collisions else
                    ('incomplete_evaluation' if incomplete else 'no_intersection_in_checked_window')),
                'evaluation_complete': not incomplete,
                'partial_reasons': incomplete[:self.max_tracks+8],
                'requested_horizon_sec': self.horizon, 'checked_horizon_sec': max(0., checked_horizon),
                'forecast_remaining_sec': origin+duration-now,
                'source_stamp': tracks.header.stamp.to_sec(), 'forecast_start': origin,
                'source_age_sec': now-tracks.header.stamp.to_sec(), 'forecast_age_sec': now-origin,
                'ego_pose_stamp': pose_stamp, 'ego_pose_age_sec': now-pose_stamp,
                'ego_speed_mps': speed, 'confirmed_tracks': sum(o.confirmed for o in tracks.objects),
                'ego_path_source': path_source,
                'ego_path_fallback_reason': path_problem if path_source == 'measured_motion' else '',
                'ego_yaw_rate_rps': odom.twist.twist.angular.z,
                'path_invalidation_generation': path_generation,
                'checked_tracks': checked, 'tentative_tracks_ignored': sum(not o.confirmed for o in tracks.objects),
                'collisions': collisions, 'max_prediction_position_std_m': max_sigma,
                'unqualified_yaw_rate_ids': unqualified, 'evaluation_ms': elapsed}

    def publish(self, result, now):
        state = result['state']
        collisions = result.get('collisions', [])
        # DiagnosticStatus.level is uint8 with standard ROS semantics. Publish
        # the signed application state separately; nearest conflict wins even
        # when another target has incomplete input or forecast coverage.
        if collisions:
            earliest = min(float(c['ttc_sec']) for c in collisions)
            collision_state = 3 if earliest <= self.stop_ttc else 2 if earliest <= self.slow_ttc else 1
        else:
            collision_state = 0 if state == 'clear' else -1
        level = {'clear': DiagnosticStatus.OK, 'collision': DiagnosticStatus.WARN,
                 'unknown': DiagnosticStatus.STALE}[state]
        values = {'state': state, 'collision_detected': ('true' if state == 'collision' else
                  'false' if state == 'clear' else 'unknown'), 'observation_only': True,
                  'ego_model': ('constant_measured_body_twist' if result.get('ego_path_source') == 'measured_motion'
                                else 'constant_measured_speed_along_active_path; stationary_holds'),
                  'obstacle_model': 'XY_box_circumcircle_plus_margin',
                  'position_sigma_inflation': 0.0,
                  'ttc_semantics': 'conservative_interval_lower_bound',
                  'stop_ttc_sec': self.stop_ttc, 'slow_ttc_sec': self.slow_ttc,
                  'warning_horizon_sec': self.horizon,
                  'collision_state': collision_state,
                  'collision_state_meaning': {-1: 'inputs_or_evaluation_unavailable',
                      0: 'no_collision_in_checked_window', 1: f'collision_within_{self.horizon:g}s',
                      2: f'collision_within_{self.slow_ttc:g}s',
                      3: f'collision_within_{self.stop_ttc:g}s'}[collision_state],
                  **result}
        values.pop('path_invalidation_generation', None)
        if collisions:
            first = collisions[0]
            values.update(track_id=first['id'], class_name=first['class_name'],
                          ttc_sec=first['ttc_sec'], collision_x=first['collision_xy'][0],
                          collision_y=first['collision_xy'][1])
        def encoded(value):
            if isinstance(value, (list, dict, bool)):
                return json.dumps(value, ensure_ascii=True, allow_nan=False, separators=(',', ':'))
            return str(value)
        status = DiagnosticStatus(level=level, name='dt/prediction_collision',
                    hardware_id='observation_only', message=result['reason'],
                    values=[KeyValue(key=key, value=encoded(value)) for key, value in sorted(values.items())])
        self.publisher.publish(DiagnosticArray(header=Header(stamp=rospy.Time.from_sec(max(0., now)),
                                               frame_id=self.world), status=[status]))
        self.state_publisher.publish(Int8(data=collision_state))

    def loop(self):
        period = 1./self.frequency
        while not self.stop.is_set() and not rospy.is_shutdown():
            wall = time.monotonic()
            now = rospy.Time.now().to_sec()
            with self.lock:
                generation = self.invalidation_generation
            try:
                if not math.isfinite(now) or now <= 0:
                    raise ValueError('waiting_for_valid_ros_time')
                if self.last_ros_time is not None and now < self.last_ros_time-1e-6:
                    self.last_clock_advance_wall = wall
                    self.reset_inputs()
                    raise ValueError('ros_clock_moved_backwards')
                if self.last_ros_time is None or now > self.last_ros_time+1e-9:
                    self.last_clock_advance_wall = wall
                elif wall-self.last_clock_advance_wall > self.input_timeout:
                    raise ValueError('ros_clock_not_advancing')
                result = self.evaluate(now, wall)
            except Exception as error:
                result = {'state': 'unknown', 'reason': str(error),
                          'evaluation_complete': False, 'checked_horizon_sec': 0.,
                          'requested_horizon_sec': self.horizon}
            self.last_ros_time = now
            try:
                # Callbacks can invalidate a snapshot while TF/geometry runs.
                # A queue-backed publish under this short lock orders the health
                # invalidation with the publication; healthy updates do not
                # cancel every assessment on a faster incoming topic.
                with self.lock:
                    path_invalidated = (result.get('ego_path_source') == 'active_path' and
                        result.get('path_invalidation_generation') != self.path_invalidation_generation)
                    if (generation != self.invalidation_generation or path_invalidated) and result['state'] != 'unknown':
                        result = {'state': 'unknown', 'reason': 'inputs_invalidated_during_evaluation',
                                  'evaluation_complete': False, 'checked_horizon_sec': 0.,
                                  'requested_horizon_sec': self.horizon}
                    self.publish(result, now)
            except Exception as error:
                rospy.logerr_throttle(2., 'dt collision diagnostic publication failed: %s', str(error))
            self.stop.wait(max(.001, period-(time.monotonic()-wall)))


if __name__ == '__main__':
    rospy.init_node('collision_monitor')
    node = CollisionMonitor()
    rospy.spin()
