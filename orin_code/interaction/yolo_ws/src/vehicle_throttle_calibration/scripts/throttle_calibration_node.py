#!/usr/bin/env python3
"""Hold RB for adjustable throttle; retain left-stick steering and LT braking."""
from collections import deque
import csv
import datetime
import json
import math
from pathlib import Path
import re
import shutil
import tempfile
import threading
import time

from dynamic_reconfigure.msg import Config
from dynamic_reconfigure.server import Server
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, Int32, String
from tf2_msgs.msg import TFMessage
import yaml

from vehicle_throttle_calibration.cfg import ThrottleCalibrationConfig
from vehicle_throttle_calibration.recording import BagRecorder, window_statistics


class ThrottleCalibration:
    SAMPLE_FIELDS = ['elapsed_s', 'ros_time', 'segment_id', 'rb_held', 'joy_fresh',
        'throttle_percent', 'command_percent', 'brake_percent', 'steering_deg',
        'final_throttle_percent', 'final_age_s', 'speed_mps', 'forward_speed_mps',
        'odom_stamp', 'odom_age_s', 'odom_header_age_s', 'x', 'y', 'z', 'yaw_rate_rps',
        'can_speed_kmh', 'can_speed_mps', 'can_kmh_age_s', 'can_mps_age_s']
    SEGMENT_FIELDS = ['segment_id', 'throttle_percent', 'start_elapsed_s', 'end_elapsed_s',
        'hold_duration_s', 'end_reason', 'speed_start_mps', 'speed_end_mps',
        'tail_samples', 'tail_duration_s', 'tail_mean_mps', 'tail_std_mps',
        'tail_slope_mps2', 'tail_final_command_percent']

    def __init__(self):
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.rb = self.joy_valid = self.record_pending = False
        self.steering = self.brake = self.throttle = 0.0
        self.joy_received = -math.inf
        self.latest = {}
        self.prebuffer = deque(maxlen=500)
        self.changes = []
        self.recorder = self.directory = self.segment = None
        self.segment_count = 0
        self.files = []
        self.rate = self.number('publish_rate_hz', 20, 1, 100)
        self.timeout = self.number('joy_timeout_seconds', .5, .05, 5)
        self.steering_scale = self.number('steering_scale_deg', 45, 0, 45)
        self.brake_deadzone = self.number('brake_deadzone_percent', .05, 0, 100)
        self.rb_button = int(self.number('rb_button', 5, 0, 100))
        self.steering_axis = int(self.number('steering_axis', 0, 0, 100))
        self.brake_axis = int(self.number('brake_axis', 2, 0, 100))
        self.project = Path(rospy.get_param('~project_root')).resolve()
        self.root = (self.project/'data/throttle_calibration').resolve()
        self.root.relative_to(self.project)
        self.label = rospy.get_param('~run_label', 'rb_throttle')
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}', self.label):
            raise ValueError('run_label must be a short filename-safe label')
        self.output_topic = rospy.get_param('~output_topic', '/cmd_ll_ctrl_raw')
        self.status_topic = rospy.resolve_name('~status')
        self.publisher = rospy.Publisher(self.output_topic, Twist, queue_size=1)
        self.status_pub = rospy.Publisher('~status', String, queue_size=1, latch=True)
        self.server = Server(ThrottleCalibrationConfig, self.reconfigure)
        definitions = [
            ('joy', rospy.get_param('~joy_topic', '/joy'), Joy),
            ('odom', rospy.get_param('~speed_topic', '/odom'), Odometry),
            ('final', rospy.get_param('~final_topic', '/cmd_ll_ctrl'), Twist),
            ('mode', '/mode_state', Int32),
            ('fast_lio', '/Odometry', Odometry), ('localization', '/localization', Odometry),
            ('laser_pose', '/laser_odom_stamped', PoseWithCovarianceStamped),
            ('can_kmh', '/vehicle/speed_kmh', Float32), ('can_mps', '/vehicle/speed_mps', Float32),
            ('tf', '/tf', TFMessage), ('tf_static', '/tf_static', TFMessage),
            ('parameters', rospy.resolve_name('~parameter_updates'), Config),
        ]
        self.subscribers = [rospy.Subscriber(topic, cls, self.receive,
            callback_args=(key, topic), queue_size=100) for key, topic, cls in definitions]
        rospy.on_shutdown(self.stop_event.set)
        rospy.loginfo('Hold RB for throttle; left stick steers; LT brakes. First RB press starts recording.')
        rospy.loginfo('Output %s. Stop the planning command mux before using this node.', self.output_topic)

    @staticmethod
    def number(name, default, low, high):
        value = float(rospy.get_param('~'+name, default))
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid parameter: '+name)
        return value

    def reconfigure(self, config, _level):
        with self.lock:
            value = float(config['throttle_percent'])
            if math.isfinite(value):
                self.throttle = max(0.0, min(100.0, value))
            config['throttle_percent'] = self.throttle
            self.changes.append(dict(ros_time=rospy.Time.now().to_sec(),
                                     throttle_percent=self.throttle))
        return config

    def receive(self, message, args):
        key, topic = args
        now, stamp = time.monotonic(), rospy.Time.now()
        with self.lock:
            if self.recorder:
                self.recorder.put(topic, message, stamp)
            else:
                self.prebuffer.append((topic, message, stamp))
            self.latest[key] = (now, message)
            if key != 'joy':
                return
            self.joy_received = now
            self.joy_valid = (len(message.buttons) > self.rb_button and
                len(message.axes) > max(self.steering_axis, self.brake_axis))
            if self.joy_valid:
                axis = message.axes[self.steering_axis]
                brake = message.axes[self.brake_axis]
                self.joy_valid = math.isfinite(axis) and math.isfinite(brake)
            if not self.joy_valid:
                self.rb = False
                return
            self.steering = max(-1.0, min(1.0, axis))*self.steering_scale
            self.brake = max(0.0, min(100.0, (1.0-brake)*50.0))
            if self.brake <= self.brake_deadzone:
                self.brake = 0.0
            self.rb = bool(message.buttons[self.rb_button])
            self.record_pending |= self.rb

    def start_recording(self):
        # Disk setup does not hold the joystick lock; releases remain responsive.
        self.root.mkdir(parents=True, exist_ok=True)
        prefix = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+self.label+'_'
        self.directory = Path(tempfile.mkdtemp(prefix=prefix, dir=str(self.root)))
        self.started = self.last_flush = time.monotonic()
        self.metadata = dict(format_version=2, run_label=self.label,
            started=datetime.datetime.now().astimezone().isoformat(),
            run_notes=rospy.get_param('~run_notes', ''), parameters=rospy.get_param('~'),
            hardware_calibration=rospy.get_param('/hardware_calibration', {}),
            speed_source='/odom.twist.twist.linear magnitude, m/s; CAN is comparison data',
            throttle_units='Final Arduino command percent; PC tanh mappings bypassed',
            statistics='Last 5 seconds of each fixed-throttle RB hold; no steady-speed acceptance test')
        self.write_metadata()
        snapshot = self.directory/'source_snapshot'
        snapshot.mkdir()
        package = Path(__file__).resolve().parents[1]
        for source in [Path(__file__).resolve(), package/'config/calibration.yaml',
                package/'cfg/ThrottleCalibration.cfg', package/'launch/calibration.launch',
                package/'src/vehicle_throttle_calibration/recording.py',
                Path('/home/paper/auto_vehicle/src/vehicle_hardware_calibration/scripts/steering_calibration_node.py')]:
            if source.is_file():
                shutil.copy2(str(source), str(snapshot/source.name))
        self.sample_writer = self.csv_writer('samples.csv', self.SAMPLE_FIELDS)
        self.segment_writer = self.csv_writer('segments.csv', self.SEGMENT_FIELDS)
        recorder = BagRecorder(self.directory)
        with self.lock:
            self.recorder = recorder
            for topic, message, stamp in self.prebuffer:
                recorder.put(topic, message, stamp)
            self.prebuffer.clear()
        rospy.loginfo('Recording started: %s', self.directory)

    def csv_writer(self, filename, fields):
        stream = (self.directory/filename).open('w', newline='')
        self.files.append(stream)
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        return writer

    def write_metadata(self):
        with self.lock:
            self.metadata['throttle_changes'] = list(self.changes)
        (self.directory/'metadata.yaml').write_text(yaml.safe_dump(self.metadata, sort_keys=False))

    def measurement(self, now, ros_time):
        row = {}
        for key, field in [('final', 'final_throttle_percent'),
                           ('can_kmh', 'can_speed_kmh'), ('can_mps', 'can_speed_mps')]:
            if key in self.latest:
                received, message = self.latest[key]
                row[field] = message.linear.x if key == 'final' else message.data
                row[{'final': 'final_age_s', 'can_kmh': 'can_kmh_age_s',
                     'can_mps': 'can_mps_age_s'}[key]] = now-received
        if 'odom' in self.latest:
            received, odom = self.latest['odom']
            v, p = odom.twist.twist.linear, odom.pose.pose.position
            row.update(speed_mps=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),
                forward_speed_mps=v.x, odom_stamp=odom.header.stamp.to_sec(),
                odom_age_s=now-received, odom_header_age_s=ros_time-odom.header.stamp.to_sec(),
                x=p.x, y=p.y, z=p.z, yaw_rate_rps=odom.twist.twist.angular.z)
        return row

    def finish_segment(self, now, reason):
        if self.segment is None:
            return
        segment = self.segment
        row = dict(segment_id=segment['id'], throttle_percent=segment['throttle'],
            start_elapsed_s=segment['start']-self.started, end_elapsed_s=now-self.started,
            hold_duration_s=now-segment['start'], end_reason=reason,
            speed_start_mps=segment['first_speed'], speed_end_mps=segment['last_speed'])
        stats = window_statistics(list(segment['window']))
        if stats:
            for target, source in [('tail_samples', 'samples'), ('tail_duration_s', 'duration_seconds'),
                    ('tail_mean_mps', 'speed_mean_mps'), ('tail_std_mps', 'speed_std_mps'),
                    ('tail_slope_mps2', 'speed_slope_mps2'),
                    ('tail_final_command_percent', 'command_mean_percent')]:
                row[target] = stats[source]
        self.segment_writer.writerow(row)
        self.segment = None

    def tick(self):
        stamp, now = rospy.Time.now(), time.monotonic()
        with self.lock:
            fresh = self.joy_valid and now-self.joy_received <= self.timeout
            active = fresh and self.rb and self.brake == 0.0
            command = (-self.brake if fresh and self.brake else self.throttle if active else 0.0)
            twist = Twist()
            twist.linear.x, twist.angular.z = command, self.steering
            if self.recorder and self.recorder.failed.is_set():
                raise RuntimeError('Recording failed: '+self.recorder.error)
            self.publisher.publish(twist)
            if self.recorder:
                self.recorder.put(self.output_topic, twist, stamp)
                if self.segment and (not active or self.throttle != self.segment['throttle']):
                    reason = ('joystick_timeout_or_invalid' if not fresh else
                              'brake' if self.brake else 'rb_release' if not self.rb else 'throttle_changed')
                    self.finish_segment(now, reason)
                if active and self.segment is None:
                    self.segment_count += 1
                    self.segment = dict(id=self.segment_count, throttle=self.throttle,
                        start=now, window=deque(), last_odom=None, first_speed=None, last_speed=None)
                row = self.measurement(now, stamp.to_sec())
                if self.segment:
                    odom_received = self.latest.get('odom', (None,))[0]
                    speed = row.get('speed_mps', math.nan)
                    if (odom_received != self.segment['last_odom'] and
                            row.get('odom_age_s', math.inf) <= .5 and math.isfinite(speed)):
                        self.segment['last_odom'] = odom_received
                        if self.segment['first_speed'] is None:
                            self.segment['first_speed'] = speed
                        self.segment['last_speed'] = speed
                        final = row.get('final_throttle_percent', math.nan)
                        if row.get('final_age_s', math.inf) > .5:
                            final = math.nan
                        self.segment['window'].append(dict(monotonic=odom_received,
                            speed_mps=speed, final_percent=final, ros_time=row['odom_stamp']))
                    window = self.segment['window']
                    while window and now-window[0]['monotonic'] > 5.0:
                        window.popleft()
                row.update(elapsed_s=now-self.started, ros_time=stamp.to_sec(),
                    segment_id=self.segment['id'] if self.segment else '', rb_held=int(self.rb),
                    joy_fresh=int(fresh), throttle_percent=self.throttle, command_percent=command,
                    brake_percent=self.brake if fresh else 0.0, steering_deg=self.steering)
                self.sample_writer.writerow(row)
                if now-self.last_flush >= 1.0:
                    for stream in self.files:
                        stream.flush()
                    self.last_flush = now
            status = String(data=json.dumps(dict(rb_held=self.rb, joy_fresh=fresh,
                throttle_percent=self.throttle, command_percent=command,
                recording=self.recorder is not None,
                session=str(self.directory) if self.directory else '')))
            self.status_pub.publish(status)
            if self.recorder:
                self.recorder.put(self.status_topic, status, stamp)

    def run(self):
        error = None
        try:
            while not rospy.is_shutdown() and not self.stop_event.is_set():
                with self.lock:
                    start = self.record_pending and self.recorder is None
                if start:
                    self.start_recording()
                self.tick()
                self.stop_event.wait(1.0/self.rate)
        except Exception as failure:
            error = str(failure)
            rospy.logerr('Throttle calibration stopped: %s', error)
        finally:
            self.stop_event.set()
            # An ordinary exit sends zero throttle and preserves steering.
            for _ in range(5):
                twist = Twist()
                twist.angular.z = self.steering
                try:
                    self.publisher.publish(twist)
                    if self.recorder:
                        self.recorder.put(self.output_topic, twist, rospy.Time.now())
                except rospy.ROSException:
                    pass
                time.sleep(.04)
            if self.directory:
                if self.recorder:
                    self.finish_segment(time.monotonic(), 'shutdown')
                    self.recorder.close()
                    if self.recorder.failed.is_set():
                        error = error or self.recorder.error
                for stream in self.files:
                    stream.close()
                self.metadata.update(ended=datetime.datetime.now().astimezone().isoformat(),
                    recording_error=error, final_throttle_percent=self.throttle)
                self.write_metadata()
                rospy.loginfo('Recording saved: %s', self.directory)
        return 1 if error else 0


if __name__ == '__main__':
    rospy.init_node('throttle_calibration')
    raise SystemExit(ThrottleCalibration().run())
