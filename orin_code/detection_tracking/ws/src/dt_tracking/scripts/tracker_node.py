#!/usr/bin/env python3
"""Read /dt/detections and publish isolated, timestamped AB3DMOT-derived tracks.

Original algorithm: Xinshuo Weng / AB3DMOT; see PROVENANCE.md and licenses/.
Starting this executable starts a ROS node. Installation never starts it.
"""

import json
import math
import threading
import time
from collections import deque

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from jsk_recognition_msgs.msg import BoundingBox, BoundingBoxArray
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from dt_msgs.msg import (Detection3DArray, Prediction3D, Prediction3DArray,
                         TrackedObject, TrackedObjectArray)
from dt_tracking.core import CLASS_DEFAULTS, Detection, MultiObjectTracker, wrap_angle


CLASS_NAMES = ['car', 'truck', 'construction_vehicle', 'bus', 'trailer',
               'barrier', 'motorcycle', 'bicycle', 'pedestrian', 'traffic_cone']


def normalized_quaternion(quaternion):
    q = np.array([quaternion.x, quaternion.y, quaternion.z, quaternion.w], dtype=float)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(q).all() or not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('invalid orientation quaternion')
    return q / norm


def rotation_from_quaternion(quaternion):
    x, y, z, w = normalized_quaternion(quaternion)
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


def pose_from_state(state):
    result = Pose()
    result.position.x, result.position.y, result.position.z = map(float, state[:3])
    result.orientation.z = math.sin(float(state[3]) * 0.5)
    result.orientation.w = math.cos(float(state[3]) * 0.5)
    return result


def transform_pose(pose, rotation, translation, rotation_quaternion):
    """Transform a new pose, including full 3D orientation; never mutate input."""
    result = Pose()
    p = pose.position
    position = rotation.dot(np.array([p.x, p.y, p.z])) + translation
    result.position = Point(*map(float, position))
    ax, ay, az, aw = rotation_quaternion
    bx, by, bz, bw = normalized_quaternion(pose.orientation)
    # Hamilton product q_target_source * q_source_box, in ROS xyzw order.
    q = np.array([aw*bx + ax*bw + ay*bz - az*by,
                  aw*by - ax*bz + ay*bw + az*bx,
                  aw*bz + ax*by - ay*bx + az*bw,
                  aw*bw - ax*bx - ay*by - az*bz])
    q /= np.linalg.norm(q)
    if not np.isfinite(position).all() or not np.isfinite(q).all():
        raise ValueError('invalid transformed visualization pose')
    result.orientation = Quaternion(*map(float, q))
    return result


class TrackingNode:
    def __init__(self):
        self.lock = threading.RLock()
        self.tracking_frame = str(rospy.get_param('~tracking_frame', 'odom')).lstrip('/')
        if not self.tracking_frame or self.tracking_frame in ('base_link', 'base_footprint'):
            raise ValueError('tracking_frame must be a continuous fixed frame, normally odom')
        self.visualization_frame = str(rospy.get_param('~visualization_frame', 'map')).lstrip('/')
        if not self.visualization_frame:
            raise ValueError('visualization_frame must be a nonempty TF frame')
        self.visualization_state = 'waiting_for_tracks'
        self.visualization_error = ''
        self.options = {
            # Unmatched-object lifetime only; this is not an input-gap limit.
            'max_age_seconds': float(rospy.get_param('~max_age_seconds', 1.0)),
            'max_detections': int(rospy.get_param('~max_detections', 128)),
            'max_tracks': int(rospy.get_param('~max_tracks', 128)),
            'association': str(rospy.get_param('~association', 'greedy')),
            'distance_gate_m': float(rospy.get_param('~distance_gate_m', 6.0)),
            'position_variance': float(rospy.get_param('~position_variance', 0.25)),
            'yaw_variance': float(rospy.get_param('~yaw_variance', 0.25)),
            'dimension_variance': float(rospy.get_param('~dimension_variance', 0.25)),
            'acceleration_std': float(rospy.get_param('~acceleration_std', 3.0)),
            'yaw_process_variance': float(rospy.get_param('~yaw_process_variance', 0.05)),
            'dimension_process_variance': float(rospy.get_param('~dimension_process_variance', 0.01)),
            'use_initial_detector_velocity': bool(rospy.get_param('~use_initial_detector_velocity', False)),
            'initial_velocity_variance': float(rospy.get_param('~initial_velocity_variance', 25.0)),
            'motion': rospy.get_param('~motion', {}),
        }
        if not isinstance(self.options['motion'], dict):
            raise ValueError('motion must be a parameter dictionary')
        if self.options['association'] not in ('greedy', 'hungarian'):
            raise ValueError('association must be greedy or hungarian')
        for name, value in self.options.items():
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(name + ' must be positive and finite')
        if self.options['max_detections'] > 256 or self.options['max_tracks'] > 256:
            raise ValueError('hard processing bound is 256 detections and 256 tracks')
        self.max_input_detections = int(rospy.get_param('~max_input_detections', 2048))
        if not self.options['max_detections'] <= self.max_input_detections <= 8192:
            raise ValueError('max_input_detections must cover max_detections and be at most 8192')
        self.tf_timeout = self.positive_param('tf_timeout', 0.03, maximum=1.0)
        self.input_timeout = self.positive_param('input_timeout_seconds', self.options['max_age_seconds'])
        self.max_input_age = self.positive_param('max_input_age_seconds', 1.0)
        self.allow_delayed_inputs = rospy.get_param('~allow_delayed_inputs', True)
        if not isinstance(self.allow_delayed_inputs, bool):
            raise ValueError('allow_delayed_inputs must be a boolean')
        self.future_tolerance = self.positive_param('future_stamp_tolerance_seconds', 0.2)
        self.tf_translation_margin = self.positive_param('tf_translation_jump_margin_m', 2.0)
        self.tf_max_speed = self.positive_param('tf_max_speed_mps', 40.0)
        self.tf_rotation_margin = self.positive_param('tf_rotation_jump_margin_rad', 0.3)
        self.tf_max_yaw_rate = self.positive_param('tf_max_yaw_rate_rps', 2.0)
        self.max_tilt = self.positive_param('max_box_tilt_rad', 0.35)
        self.max_coordinate = self.positive_param('max_coordinate_m', 1000000.0)
        self.max_dimension = self.positive_param('max_box_dimension_m', 40.0)
        self.max_detector_speed = self.positive_param('max_detector_speed_mps', 100.0)
        self.show_track_labels = bool(rospy.get_param('~show_track_labels', True))
        self.show_track_cubes = bool(rospy.get_param('~show_track_cubes', True))
        self.show_track_paths = bool(rospy.get_param('~show_track_paths', True))
        self.show_predictions = bool(rospy.get_param('~show_predictions', True))
        self.publish_track_boxes = bool(rospy.get_param('~publish_track_boxes', True))
        self.prediction_horizon = self.positive_param('prediction_horizon_sec', 5.0, maximum=10.0)
        self.prediction_yaw_rate_scale = self.positive_param('prediction_yaw_rate_scale', 0.5, maximum=1.0)
        self.prediction_step = 0.1
        self.prediction_sample_count = int(round(self.prediction_horizon/self.prediction_step))+1
        if not math.isclose(self.prediction_horizon/self.prediction_step,
                            self.prediction_sample_count-1, abs_tol=1e-7):
            raise ValueError('prediction_horizon_sec must be a multiple of 0.1 seconds')
        self.history_seconds = self.positive_param('history_seconds', 3.0, maximum=30.0)
        self.history_max_points = int(rospy.get_param('~history_max_points', 50))
        if not 2 <= self.history_max_points <= 50:
            raise ValueError('history_max_points must be between 2 and 50')
        self.history_max_gap = self.positive_param('history_max_gap_seconds', 0.5, maximum=5.0)
        self.track_label_height = self.positive_param('track_label_height_m', 0.55, maximum=5.0)
        self.track_path_width = self.positive_param('track_path_width_m', 0.08, maximum=1.0)
        self.track_history = {}
        self.history_coasting_ids = set()
        self.last_history_stamp = None
        self.min_score = float(rospy.get_param('~min_score', 0.2))
        if not math.isfinite(self.min_score) or not 0 <= self.min_score <= 1:
            raise ValueError('min_score must be between zero and one')
        self.class_names = list(rospy.get_param('~class_names', CLASS_NAMES))
        if len(self.class_names) != len(set(self.class_names)) or len(self.class_names) > 256:
            raise ValueError('class_names must contain unique labels and at most 256 entries')
        self.tracked_classes = set(rospy.get_param(
            '~tracked_classes', ['car', 'truck', 'bus', 'motorcycle', 'bicycle', 'pedestrian']))
        if not self.tracked_classes or not self.tracked_classes.issubset(CLASS_DEFAULTS):
            raise ValueError('tracked_classes must be a nonempty subset of the seven supported classes')
        self.tracker = MultiObjectTracker(self.options)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.track_pub = self.publisher('/dt/tracks', TrackedObjectArray)
        self.prediction_pub = self.publisher('/dt/predictions', Prediction3DArray)
        self.box_pub = self.publisher('/dt/tracks/boxes', BoundingBoxArray)
        self.marker_pub = self.publisher('/dt/tracks/markers', MarkerArray)
        self.status_pub = self.publisher('/dt/tracks/status', String)
        self.last_valid_wall = None
        self.input_timed_out = False
        self.last_published_track_count = 0
        self.last_valid_prediction_count = 0
        self.last_prediction_reasons = {}
        self.last_velocity_sources = {}
        self.last_prediction_motion = {}
        self.last_header = Header(frame_id=self.tracking_frame)
        self.previous_transform = None
        self.current_event = 'waiting_for_detections'
        self.counters = {'messages': 0, 'invalid_detections': 0, 'filtered_detections': 0,
                         'detection_overflow': 0, 'tf_failures': 0, 'resets': 0,
                         'stale_inputs': 0, 'accepted_delayed_inputs': 0, 'duplicate_stamps': 0,
                         'input_timeouts': 0, 'stream_resumptions': 0}
        self.stale = True
        self.last_status_wall = 0.0
        self.subscriber = rospy.Subscriber('/dt/detections', Detection3DArray, self.callback,
                                           queue_size=1, buff_size=2**20, tcp_nodelay=True)
        # Wall time is intentional: replay pauses and ROS clock jumps must not
        # retain apparently usable objects indefinitely or kill a rospy.Timer.
        self.stop_watchdog = threading.Event()
        self.watchdog_thread = threading.Thread(target=self.watchdog_loop, name='dt_tracking_watchdog', daemon=True)
        self.watchdog_thread.start()
        rospy.on_shutdown(self.on_shutdown)
        self.publish_status('waiting_for_detections')

    @staticmethod
    def positive_param(name, default, maximum=None):
        result = float(rospy.get_param('~' + name, default))
        if not math.isfinite(result) or result <= 0 or (maximum is not None and result > maximum):
            raise ValueError(name + ' is outside the permitted range')
        return result

    @staticmethod
    def publisher(topic, message_type):
        resolved = rospy.resolve_name(topic)
        if not resolved.startswith('/dt/'):
            raise ValueError('tracker output must remain under /dt/: ' + resolved)
        return rospy.Publisher(topic, message_type, queue_size=1, latch=False)

    def measurement_age_seconds(self, stamp=None):
        timestamp = self.last_header.stamp.to_sec() if stamp is None else stamp
        now = rospy.Time.now().to_sec()
        if not math.isfinite(timestamp) or timestamp <= 0 or not math.isfinite(now) or now <= 0:
            return None
        age = now - timestamp
        return age if math.isfinite(age) else None

    def publish_status(self, event, extra=None):
        self.current_event = event
        input_age = self.measurement_age_seconds()
        input_delayed = input_age is not None and input_age > self.max_input_age
        measurement_fresh = (not self.stale and input_age is not None and
                             -self.future_tolerance <= input_age <= self.max_input_age)
        payload = {'component': 'dt_tracking', 'event': event, 'stale': self.stale,
                   'allow_delayed_inputs': self.allow_delayed_inputs,
                   'max_input_age_seconds': self.max_input_age,
                   'input_age_sec': input_age, 'input_delayed': input_delayed,
                   'measurement_fresh': measurement_fresh,
                   'last_input_gap_sec': self.tracker.last_input_gap,
                   'input_timeout_seconds': self.input_timeout,
                   'unmatched_max_age_seconds': self.options['max_age_seconds'],
                   'stream_gap_resets_enabled': False,
                   'tracking_frame': self.tracking_frame,
                   'visualization_frame': self.visualization_frame,
                   'visualization_state': self.visualization_state,
                   'visualization_error': self.visualization_error,
                   'last_detection_stamp': self.last_header.stamp.to_sec(),
                   'tracks': len(self.tracker.tracks),
                   'retained_tracks': len(self.tracker.tracks) if self.stale else 0,
                   'published_tracks': self.last_published_track_count,
                   'valid_predictions': self.last_valid_prediction_count,
                   'prediction_reasons': self.last_prediction_reasons,
                   'track_velocity_sources': self.last_velocity_sources,
                   'prediction_motion': self.last_prediction_motion,
                   'prediction_horizon_sec': self.prediction_horizon,
                   'prediction_yaw_rate_scale': self.prediction_yaw_rate_scale,
                   'prediction_step_sec': self.prediction_step,
                   'prediction_time_basis': 'header=acquisition; points=forecast_start+offset',
                   'yaw_rate_definition': 'planar motion course; not detector box heading',
                   'counters': self.counters.copy()}
        if extra:
            payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True, allow_nan=False)))
        self.last_status_wall = time.monotonic()

    def reset_and_clear(self, reason, header=None):
        self.tracker.reset(reason)
        self.input_timed_out = False
        self.clear_track_history()
        self.previous_transform = None
        self.counters['resets'] += 1
        self.stale = True
        if header is not None:
            self.last_header = Header(seq=header.seq, stamp=header.stamp, frame_id=self.tracking_frame)
        self.publish_tracks([], self.last_header)
        self.publish_status(reason)

    def clear_timed_out_output(self):
        # With no new measurement, hide stale output without destroying the KF,
        # IDs, last acquisition stamp or input-TF continuity reference. No timer
        # prediction occurs. A new real detection must pass normal association.
        self.stale = True
        self.input_timed_out = True
        self.counters['input_timeouts'] += 1
        for track in self.tracker.tracks:
            track.motion.invalidate_prediction('input_timeout')
        self.clear_track_history()
        self.publish_tracks([], self.last_header)
        self.publish_status('input_timeout_output_cleared_state_retained')

    def get_transform(self, source_frame, stamp):
        if source_frame == self.tracking_frame:
            return np.eye(3), np.zeros(3)
        transform = self.tf_buffer.lookup_transform(self.tracking_frame, source_frame, stamp,
                                                   rospy.Duration(self.tf_timeout)).transform
        rotation = rotation_from_quaternion(transform.rotation)
        translation = np.array([transform.translation.x, transform.translation.y,
                                transform.translation.z], dtype=float)
        if not np.isfinite(translation).all() or np.max(np.abs(translation)) > self.max_coordinate:
            raise ValueError('invalid TF translation')
        return rotation, translation

    def get_visualization_transform(self, stamp):
        if self.visualization_frame == self.tracking_frame:
            return np.eye(3), np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])
        transform = self.tf_buffer.lookup_transform(
            self.visualization_frame, self.tracking_frame, stamp,
            rospy.Duration(self.tf_timeout)).transform
        quaternion = normalized_quaternion(transform.rotation)
        rotation = rotation_from_quaternion(transform.rotation)
        translation = np.array([transform.translation.x, transform.translation.y,
                                transform.translation.z], dtype=float)
        if not np.isfinite(translation).all() or np.max(np.abs(translation)) > self.max_coordinate:
            raise ValueError('invalid visualization TF translation')
        return rotation, translation, quaternion

    def transform_discontinuity(self, source_frame, stamp, rotation, translation):
        current = (source_frame, stamp, rotation, translation)
        previous, self.previous_transform = self.previous_transform, current
        if previous is None:
            return None
        previous_frame, previous_stamp, previous_rotation, previous_translation = previous
        if previous_frame != source_frame:
            return 'source_frame_changed_reset'
        dt = stamp - previous_stamp
        if dt <= 0:
            return 'backward_timestamp_reset' if dt < 0 else None
        displacement = float(np.linalg.norm(translation - previous_translation))
        relative_rotation = rotation.dot(previous_rotation.T)
        angle = math.acos(float(np.clip((np.trace(relative_rotation) - 1.0) * 0.5, -1.0, 1.0)))
        if (displacement > self.tf_translation_margin + self.tf_max_speed * dt or
                angle > self.tf_rotation_margin + self.tf_max_yaw_rate * dt):
            return 'tf_discontinuity_reset'
        return None

    def convert_detection(self, message, rotation, translation):
        class_id = int(message.class_id)
        if class_id >= len(self.class_names) or message.class_name != self.class_names[class_id]:
            raise ValueError('class name/id mismatch')
        if message.class_name not in self.tracked_classes:
            self.counters['filtered_detections'] += 1
            return None
        score = float(message.score)
        if not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError('invalid detection confidence')
        if score < self.min_score:
            self.counters['filtered_detections'] += 1
            return None
        p, d = message.pose.position, message.dimensions
        position = np.array([p.x, p.y, p.z], dtype=float)
        dimensions = np.array([d.x, d.y, d.z], dtype=float)
        if (not np.isfinite(position).all() or np.max(np.abs(position)) > self.max_coordinate or
                not np.isfinite(dimensions).all() or np.min(dimensions) < 0.01 or
                np.max(dimensions) > self.max_dimension):
            raise ValueError('nonfinite or out-of-range position/dimensions')
        world_position = rotation.dot(position) + translation
        box_rotation = rotation.dot(rotation_from_quaternion(message.pose.orientation))
        tilt = math.acos(float(np.clip(box_rotation[2, 2], -1.0, 1.0)))
        if tilt > self.max_tilt or np.max(np.abs(world_position)) > self.max_coordinate:
            raise ValueError('box outside upright tracking model or coordinate bounds')
        yaw = math.atan2(box_rotation[1, 0], box_rotation[0, 0])
        velocity = None
        if message.velocity_valid:
            v = message.velocity
            candidate = rotation.dot(np.array([v.x, v.y, v.z], dtype=float))
            if not np.isfinite(candidate).all() or np.linalg.norm(candidate) > self.max_detector_speed:
                raise ValueError('invalid reported velocity')
            velocity = candidate
        return Detection(class_id, message.class_name, score,
                         np.concatenate((world_position, [yaw], dimensions)), velocity)

    def callback(self, message):
        with self.lock:
            started = time.monotonic()
            self.counters['messages'] += 1
            source_frame = message.header.frame_id.lstrip('/')
            stamp = message.header.stamp.to_sec()
            if not source_frame or not math.isfinite(stamp) or stamp <= 0:
                self.reset_and_clear('invalid_message_header')
                return
            now = rospy.Time.now().to_sec()
            if not math.isfinite(now) or now <= 0:
                self.reset_and_clear('ros_clock_unavailable')
                return
            input_age = now - stamp
            if not math.isfinite(input_age):
                self.reset_and_clear('invalid_timestamp_age')
                return
            if input_age < -self.future_tolerance:
                self.counters['stale_inputs'] += 1
                self.reset_and_clear('future_detection_rejected', message.header)
                return
            input_delayed = input_age > self.max_input_age
            if input_delayed and not self.allow_delayed_inputs:
                self.counters['stale_inputs'] += 1
                self.reset_and_clear('delayed_detection_rejected', message.header)
                return
            if self.tracker.last_stamp is not None and stamp == self.tracker.last_stamp:
                self.counters['duplicate_stamps'] += 1
                self.publish_status('duplicate_timestamp_ignored')
                return
            try:
                rotation, translation = self.get_transform(source_frame, message.header.stamp)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException, ValueError) as error:
                self.counters['tf_failures'] += 1
                self.reset_and_clear('tf_unavailable', message.header)
                rospy.logwarn_throttle(2.0, 'dt_tracking TF unavailable: %s', str(error))
                return
            reset_event = self.transform_discontinuity(source_frame, stamp, rotation, translation)
            if reset_event is not None:
                self.reset_and_clear(reset_event, message.header)
                self.previous_transform = (source_frame, stamp, rotation, translation)
            count = len(message.detections)
            if count > self.max_input_detections:
                self.counters['detection_overflow'] += count
                self.reset_and_clear('input_detection_capacity_exceeded', message.header)
                return
            detections = []
            # Validate at most max_input_detections, then rank supported classes
            # globally: CenterPoint outputs can be grouped by detection task.
            for detection in message.detections:
                try:
                    converted = self.convert_detection(detection, rotation, translation)
                    if converted is not None:
                        detections.append(converted)
                except (ValueError, TypeError, OverflowError):
                    self.counters['invalid_detections'] += 1
            limit = self.options['max_detections']
            self.counters['detection_overflow'] += max(0, len(detections) - limit)
            detections = sorted(detections, key=lambda detection: detection.score, reverse=True)[:limit]
            try:
                tracks = self.tracker.update(detections, stamp)
                if tracks is None:
                    self.publish_status(self.tracker.last_event)
                    return
                if self.tracker.last_event.endswith('_reset'):
                    self.counters['resets'] += 1
                    self.clear_track_history()
                if input_delayed:
                    self.counters['accepted_delayed_inputs'] += 1
                    rospy.logwarn_throttle(2.0, 'dt_tracking processing delayed input (%.3fs old)', input_age)
                self.last_header = Header(seq=message.header.seq, stamp=message.header.stamp,
                                          frame_id=self.tracking_frame)
                self.last_valid_wall = time.monotonic()
                self.stale = False
                resumed = self.input_timed_out
                self.input_timed_out = False
                if resumed:
                    self.counters['stream_resumptions'] += 1
                self.publish_tracks(tracks, self.last_header)
                event = reset_event or self.tracker.last_event
                if resumed and event == 'ok':
                    event = 'input_resumed'
                self.publish_status(event,
                                    {'accepted_detections': len(detections),
                                     'callback_ms': (time.monotonic() - started) * 1000.0})
            except Exception as error:
                # Clear old visualization and report unavailable on numerical errors.
                # Empty shadow tracks are NOT a statement that the road is clear.
                self.reset_and_clear('tracking_error', message.header)
                rospy.logerr_throttle(2.0, 'dt_tracking rejected update: %s', str(error))

    def clear_track_history(self):
        self.track_history.clear()
        self.history_coasting_ids.clear()
        self.last_history_stamp = None

    def prepare_track_history(self, tracks, stamp):
        # Keep visualization state bounded by the current confirmed track set.
        if self.last_history_stamp is not None and stamp < self.last_history_stamp:
            self.clear_track_history()
        self.last_history_stamp = stamp
        active_ids = {track.identifier for track in tracks if self.tracker.is_confirmed(track)}
        for identifier in list(self.track_history):
            if identifier not in active_ids:
                del self.track_history[identifier]
        self.history_coasting_ids.intersection_update(active_ids)
        if not self.show_track_paths:
            self.clear_track_history()
            return
        for history in self.track_history.values():
            while history and stamp - history[0][0] > self.history_seconds:
                history.popleft()

    def update_track_history(self, obj, stamp):
        history = self.track_history.setdefault(obj.id, deque(maxlen=self.history_max_points))
        if obj.time_since_update > 1e-6:
            # Retain only observed centers; no prediction is added to the trail.
            self.history_coasting_ids.add(obj.id)
            return history
        if obj.id in self.history_coasting_ids:
            history.clear()  # Do not join the two sides of a missed-detection gap.
            self.history_coasting_ids.discard(obj.id)
        if history and (stamp < history[-1][0] or stamp - history[-1][0] > self.history_max_gap):
            history.clear()
        if not history or stamp > history[-1][0]:
            p = obj.pose.position
            history.append((stamp, p.x, p.y, p.z))
        return history

    def prediction_for_track(self, track, stamp, forecast_start, confirmed):
        """Publishable forecast from a copied motion state; never advance association."""
        prediction = Prediction3D(id=track.identifier, class_id=track.class_id,
                                  class_name=track.class_name)
        try:
            forecast = track.motion.forecast(stamp, forecast_start, self.prediction_horizon,
                                             self.prediction_step, yaw_rate_scale=self.prediction_yaw_rate_scale)
            prediction.model = forecast['model']
            prediction.reason = forecast['reason']
            prediction.motion_valid = bool(forecast['motion_valid'])
            prediction.yaw_rate_valid = bool(forecast['yaw_rate_valid'])
            observation_stamp = float(forecast['last_observation_stamp'])
            if (not math.isfinite(observation_stamp) or observation_stamp < 0 or
                    observation_stamp > stamp or
                    (prediction.motion_valid and observation_stamp <= 0)):
                raise ValueError('invalid accepted-motion observation timestamp')
            prediction.last_observation_stamp = rospy.Time.from_sec(observation_stamp)
            prediction.velocity = Vector3(float(forecast['velocity_xy'][0]),
                                          float(forecast['velocity_xy'][1]), 0.0)
            for field in ('speed', 'yaw_rate', 'speed_std', 'yaw_rate_std'):
                setattr(prediction, field, float(forecast[field]))
            numbers = [prediction.velocity.x, prediction.velocity.y, prediction.speed,
                       prediction.yaw_rate, prediction.speed_std, prediction.yaw_rate_std]
            if not all(math.isfinite(value) for value in numbers):
                raise ValueError('nonfinite motion metadata')
            if (min(prediction.speed, prediction.speed_std, prediction.yaw_rate_std) < 0 or
                    (prediction.yaw_rate_valid and not prediction.motion_valid) or
                    (forecast['valid'] and not prediction.motion_valid) or
                    not math.isclose(prediction.speed,
                                     math.hypot(prediction.velocity.x, prediction.velocity.y),
                                     rel_tol=1e-6, abs_tol=1e-6)):
                raise ValueError('inconsistent motion metadata')
            prediction.valid = bool(forecast['valid']) and confirmed
            if forecast['valid'] and not confirmed:
                prediction.reason = 'unconfirmed_track'
            if prediction.valid:
                offsets = np.asarray(forecast['time_from_start'], dtype=float)
                positions = np.asarray(forecast['positions_xy'], dtype=float)
                uncertainty = np.asarray(forecast['position_std'], dtype=float)
                count = self.prediction_sample_count
                if (offsets.shape != (count,) or positions.shape != (count, 2) or
                        uncertainty.shape != (count,) or not np.isfinite(offsets).all() or
                        not np.isfinite(positions).all() or not np.isfinite(uncertainty).all() or
                        np.any(uncertainty < 0) or
                        not np.allclose(offsets, np.linspace(0, self.prediction_horizon, count))):
                    raise ValueError('invalid forecast samples')
                prediction.time_from_start = [rospy.Duration.from_sec(float(t)) for t in offsets]
                # Planar motion model: retain the source box's vertical center.
                z = float(track.state[2])
                prediction.positions = [Point(float(p[0]), float(p[1]), z) for p in positions]
                prediction.position_std = uncertainty.tolist()
        except Exception as error:
            # Forecast failure must not erase otherwise valid association state.
            prediction = Prediction3D(id=track.identifier, class_id=track.class_id,
                                      class_name=track.class_name, reason='forecast_error')
            rospy.logwarn_throttle(2.0, 'dt_tracking prediction unavailable: %s', str(error))
        return prediction

    def add_track_annotations(self, markers, obj, prediction, header, rotation, translation, input_age):
        marker_id = int(obj.id % 0x7FFFFFFF)
        coasting = obj.time_since_update > 1e-6
        delayed = input_age is not None and input_age > self.max_input_age
        if self.show_track_labels:
            label = Marker(header=header, ns='dt_track_labels', id=marker_id,
                           type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            anchor = np.array([obj.pose.position.x, obj.pose.position.y,
                               obj.pose.position.z + obj.dimensions.z * 0.5 + 0.4])
            label.pose.position = Point(*map(float, rotation.dot(anchor) + translation))
            label.pose.orientation.w = 1.0
            label.scale.z = self.track_label_height
            label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 1.0, 1.0
            if delayed:
                label.color.r, label.color.g, label.color.b = 1.0, 0.7, 0.15
            label.text = '{} #{}'.format(obj.class_name, obj.id)
            if not prediction.valid:
                label.text += ' [{}]'.format(prediction.reason)
            label.lifetime = rospy.Duration(self.input_timeout)
            markers.markers.append(label)
        if self.show_predictions and prediction.valid:
            path = Marker(header=header, ns='dt_predictions', id=marker_id,
                          type=Marker.LINE_STRIP, action=Marker.ADD)
            path.pose.orientation.w = 1.0
            path.scale.x = self.track_path_width
            path.color.r, path.color.g, path.color.b, path.color.a = 0.2, 0.9, 1.0, 0.95
            if delayed:
                path.color.r, path.color.g, path.color.b = 1.0, 0.65, 0.0
            # All future points use one source-time map<-odom transform. No TF
            # lookup is requested at forecast_start or at a future timestamp.
            positions = np.array([[p.x, p.y, p.z] for p in prediction.positions])
            transformed = positions.dot(rotation.T) + translation
            if not np.isfinite(transformed).all():
                raise ValueError('invalid transformed forecast')
            path.points = [Point(*map(float, position)) for position in transformed]
            path.lifetime = rospy.Duration(self.input_timeout)
            markers.markers.append(path)
        if self.show_track_paths:
            history = self.track_history.get(obj.id, ())
            if len(history) >= 2:
                path = Marker(header=header, ns='dt_track_paths', id=marker_id,
                              type=Marker.LINE_STRIP, action=Marker.ADD)
                path.pose.orientation.w = 1.0
                path.scale.x = self.track_path_width
                path.color.r, path.color.g, path.color.b = 0.6, 0.6, 0.6
                if delayed:
                    path.color.r, path.color.g, path.color.b = 1.0, 0.65, 0.0
                path.color.a = 0.45 if coasting else 0.9
                # All historical points remain stored in the tracking frame. Use
                # the one CURRENT acquisition transform for the complete trail.
                positions = np.array([entry[1:] for entry in history])
                positions = positions.dot(rotation.T) + translation
                path.points = [Point(*map(float, position)) for position in positions]
                path.lifetime = rospy.Duration(self.input_timeout)
                markers.markers.append(path)

    def publish_tracks(self, tracks, header):
        result = TrackedObjectArray(header=header)
        forecast_start = rospy.Time.now()
        predictions = Prediction3DArray(header=header, forecast_start=forecast_start,
                                        horizon=rospy.Duration(self.prediction_horizon))
        confirmed_objects = []
        self.last_prediction_reasons = {}
        self.last_velocity_sources = {}
        self.last_prediction_motion = {}
        stamp = header.stamp.to_sec()
        self.prepare_track_history(tracks, stamp)
        for track in tracks:
            state = track.state
            confirmed = self.tracker.is_confirmed(track)
            obj = TrackedObject()
            obj.id, obj.class_id, obj.class_name = track.identifier, track.class_id, track.class_name
            obj.score = track.score
            obj.pose = pose_from_state(state)
            obj.dimensions = Vector3(*map(float, state[4:7]))
            prediction = self.prediction_for_track(track, stamp, forecast_start.to_sec(), confirmed)
            predictions.predictions.append(prediction)
            if prediction.motion_valid:
                obj.velocity = prediction.velocity
                self.last_velocity_sources[str(obj.id)] = 'motion_estimator_at_acquisition'
            else:
                obj.velocity = Vector3(*map(float, state[7:10]))
                self.last_velocity_sources[str(obj.id)] = 'association_cv_fallback'
            self.last_prediction_reasons[str(obj.id)] = prediction.reason
            self.last_prediction_motion[str(obj.id)] = {
                'model': prediction.model,
                'yaw_rate_rps': prediction.yaw_rate,
                'forecast_yaw_rate_rps': prediction.yaw_rate * self.prediction_yaw_rate_scale,
                'yaw_rate_std_rps': prediction.yaw_rate_std,
                'yaw_rate_valid': prediction.yaw_rate_valid,
            }
            covariance = np.zeros((6, 6))
            indices = [0, 1, 2, 5]
            covariance[np.ix_(indices, indices)] = track.kf.P[np.ix_([0, 1, 2, 3], [0, 1, 2, 3])]
            covariance[3, 3] = covariance[4, 4] = 1e6  # roll/pitch are not estimated
            obj.pose_covariance = covariance.reshape(-1).tolist()
            obj.confirmed, obj.hits = confirmed, track.hits
            obj.time_since_update = max(0.0, stamp - track.last_seen)
            result.objects.append(obj)
            # Visualization boxes show confirmed tracks only. jsk BoundingBox has
            # no velocity/confirmation fields; dt_msgs is the authoritative output.
            if not confirmed:
                continue
            confirmed_objects.append((obj, prediction))
            if self.show_track_paths:
                # Observation history is independent of visualization TF health.
                self.update_track_history(obj, stamp)
        self.last_published_track_count = len(result.objects)
        self.last_valid_prediction_count = sum(int(p.valid) for p in predictions.predictions)
        self.track_pub.publish(result)
        self.prediction_pub.publish(predictions)
        visual_header = Header(seq=header.seq, stamp=header.stamp, frame_id=self.visualization_frame)
        boxes = BoundingBoxArray(header=visual_header)
        markers = MarkerArray(markers=[Marker(header=visual_header, action=Marker.DELETEALL)])
        self.visualization_error = ''
        self.visualization_state = 'cleared' if self.stale else 'empty'
        # Empty/reset/watchdog clears need no TF and retain the original timestamp.
        if confirmed_objects:
            try:
                rotation, translation, quaternion = self.get_visualization_transform(header.stamp)
                input_age = self.measurement_age_seconds(stamp)
                delayed = input_age is not None and input_age > self.max_input_age
                for obj, prediction in confirmed_objects:
                    visual_pose = transform_pose(obj.pose, rotation, translation, quaternion)
                    if self.publish_track_boxes:
                        box = BoundingBox(header=visual_header, pose=visual_pose, dimensions=obj.dimensions,
                                          value=float(obj.score), label=obj.id)
                        boxes.boxes.append(box)
                    if self.show_track_cubes:
                        marker = Marker(header=visual_header, ns='dt_tracks', id=int(obj.id % 0x7FFFFFFF),
                                        type=Marker.CUBE, action=Marker.ADD, pose=visual_pose, scale=obj.dimensions)
                        marker.color.r, marker.color.g, marker.color.b = 0.15, 0.85, 0.3
                        if delayed:
                            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.65, 0.0
                        marker.color.a = 0.35 if obj.time_since_update > 0.0 else 0.65
                        marker.lifetime = rospy.Duration(self.input_timeout)
                        markers.markers.append(marker)
                    self.add_track_annotations(markers, obj, prediction, visual_header,
                                               rotation, translation, input_age)
                self.visualization_state = 'ready'
            except (tf2_ros.TransformException, ValueError, OverflowError, FloatingPointError) as error:
                # Missing display TF does not invalidate odom tracking or history.
                # Publish only a clear, never partially transformed geometry.
                boxes = BoundingBoxArray(header=visual_header)
                markers = MarkerArray(markers=[Marker(header=visual_header, action=Marker.DELETEALL)])
                self.visualization_state = 'tf_unavailable'
                self.visualization_error = str(error)
                rospy.logwarn_throttle(2.0, 'dt_tracking visualization unavailable: %s', str(error))
        self.box_pub.publish(boxes)
        self.marker_pub.publish(markers)

    def watchdog_loop(self):
        while not self.stop_watchdog.wait(0.1) and not rospy.is_shutdown():
            try:
                self.watchdog()
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    rospy.logwarn_throttle(2.0, 'dt_tracking watchdog publish failed')

    def watchdog(self):
        with self.lock:
            now = time.monotonic()
            if self.last_valid_wall is not None and not self.stale and now - self.last_valid_wall > self.input_timeout:
                # No synthetic new timestamp or fake detector freshness: only empty
                # arrays and deletion markers, stamped with the last input timestamp.
                self.clear_timed_out_output()
            elif now - self.last_status_wall > 1.0:
                self.publish_status(self.current_event)

    def on_shutdown(self):
        self.stop_watchdog.set()
        with self.lock:
            try:
                self.reset_and_clear('node_shutdown')
            except rospy.ROSException:
                pass


if __name__ == '__main__':
    rospy.init_node('tracker')
    TrackingNode()
    rospy.spin()
