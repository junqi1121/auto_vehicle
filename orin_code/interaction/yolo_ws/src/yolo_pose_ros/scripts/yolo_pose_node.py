#!/usr/bin/env python3

import os
import sys
import importlib.util
import time
import math
import threading
import traceback

import rospy
import rospkg
import cv2
import torch
import numpy as np

from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32, String
from geometry_msgs.msg import Point32
from cv_bridge import CvBridge
from ultralytics import YOLO

from yolo_pose_ros.msg import PersonPose
from yolo_pose_ros.msg import PersonPoseArray


# ============================================================
# COCO-17 keypoint indices
# ============================================================

NOSE = 0
LEFT_EYE = 1
RIGHT_EYE = 2
LEFT_EAR = 3
RIGHT_EAR = 4

LEFT_SHOULDER = 5
RIGHT_SHOULDER = 6

LEFT_ELBOW = 7
RIGHT_ELBOW = 8

LEFT_WRIST = 9
RIGHT_WRIST = 10

LEFT_HIP = 11
RIGHT_HIP = 12

LEFT_KNEE = 13
RIGHT_KNEE = 14

LEFT_ANKLE = 15
RIGHT_ANKLE = 16


SKELETON = (
    (15, 13),
    (13, 11),
    (16, 14),
    (14, 12),
    (11, 12),

    (5, 11),
    (6, 12),

    (5, 6),

    (5, 7),
    (7, 9),

    (6, 8),
    (8, 10),

    (1, 2),

    (0, 1),
    (0, 2),

    (1, 3),
    (2, 4),

    (3, 5),
    (4, 6)
)


class PoseWaveStopNode:

    def __init__(self):

        rospy.init_node(
            "pose_wave_stop"
        )

        rospy.loginfo(
            "Starting YOLO26 Pose + ByteTrack + Wave Detection..."
        )

        self.bridge = CvBridge()

        # ====================================================
        # ROS package path
        # ====================================================

        package_path = rospkg.RosPack().get_path(
            "yolo_pose_ros"
        )

        # ====================================================
        # Parameters - YOLO
        # ====================================================

        self.model_name = rospy.get_param(
            "~model",
            "yolo26n-pose.pt"
        )

        if str(self.model_name).lower().endswith(".engine"):
            # TensorRT 8.5 的 nptype 仍引用 NumPy 1.24 已删除的别名。
            if "bool" not in np.__dict__:
                np.bool = np.bool_
            if not os.path.isfile(self.model_name):
                raise FileNotFoundError("TensorRT engine not found: " + self.model_name)
            # JetPack 的 TensorRT 位于系统 Python 目录，Conda 默认无法找到。
            if importlib.util.find_spec("tensorrt") is None:
                sys.path.append("/usr/lib/python%d.%d/dist-packages" % sys.version_info[:2])
            if importlib.util.find_spec("tensorrt") is None:
                raise RuntimeError("TensorRT is unavailable in the active Python environment")

        self.device = rospy.get_param(
            "~device",
            "0"
        )

        if (str(self.model_name).lower().endswith(".engine")
                and str(self.device).lower() == "cpu"):
            raise RuntimeError("TensorRT engine cannot run on CPU; set ~device to 0")

        # 降低一些，改善遮挡/重叠时漏检
        self.conf = float(
            rospy.get_param(
                "~conf",
                0.10
            )
        )

        # 高重叠情况下减少互相压框
        self.iou = float(
            rospy.get_param(
                "~iou",
                0.80
            )
        )

        # 比640更适合多人/远距离
        self.imgsz = int(
            rospy.get_param(
                "~imgsz",
                640
            )
        )

        self.max_det = int(
            rospy.get_param(
                "~max_det",
                50
            )
        )

        # ====================================================
        # Parameters - keypoints
        # ====================================================

        self.keypoint_threshold = float(
            rospy.get_param(
                "~keypoint_threshold",
                0.40
            )
        )

        # ====================================================
        # ByteTrack config
        # ====================================================

        self.tracker_path = rospy.get_param(
            "~tracker",
            os.path.join(
                package_path,
                "config",
                "bytetrack_occlusion.yaml"
            )
        )

        # ====================================================
        # Wave detection parameters
        # ====================================================

        self.window_seconds = float(
            rospy.get_param(
                "~window_seconds",
                2
            )
        )

        self.min_amplitude = float(
            rospy.get_param(
                "~min_amplitude",
                0.12
            )
        )

        self.min_duration = float(
            rospy.get_param(
                "~min_duration",
                0.35
            )
        )

        self.hold_seconds = float(
            rospy.get_param(
                "~hold_seconds",
                0.60
            )
        )

        # 轨迹中手腕处于肩附近或以上的采样比例。
        self.hand_above_ratio = float(rospy.get_param("~hand_above_ratio", 0.45))
        # 手腕可低于同侧肩部的最大距离，以身体尺度归一化。
        self.hand_height_margin = float(rospy.get_param("~hand_height_margin", 0.8))
        if not math.isfinite(self.hand_height_margin) or self.hand_height_margin < 0:
            raise ValueError("~hand_height_margin must be finite and nonnegative")
        self.min_motion_segments = int(rospy.get_param("~min_motion_segments", 2))
        if not 0.0 <= self.hand_above_ratio <= 1.0:
            raise ValueError("~hand_above_ratio must be between 0 and 1")
        if self.min_motion_segments < 2:
            raise ValueError("~min_motion_segments must be at least 2")

        self.min_segment_samples = int(rospy.get_param("~min_segment_samples", 3))
        self.min_segment_duration = float(rospy.get_param("~min_segment_duration", 0.15))
        if self.min_segment_samples < 3:
            raise ValueError("~min_segment_samples must be at least 3")
        if not math.isfinite(self.min_segment_duration) or self.min_segment_duration <= 0:
            raise ValueError("~min_segment_duration must be finite and greater than zero")

        # 有效点间隔过大时不跨遮挡连接动作（兼容默认 5 Hz）。
        self.gesture_max_gap = float(rospy.get_param("~gesture_max_gap", 0.5))
        if not math.isfinite(self.gesture_max_gap) or self.gesture_max_gap <= 0:
            raise ValueError("~gesture_max_gap must be finite and positive")

        # 上下运动需明显大于横向运动，排除左右挥手伴随的轻微起伏
        self.vertical_ratio = float(
            rospy.get_param(
                "~vertical_ratio",
                1.5
            )
        )

        # 过滤小抖动
        self.direction_epsilon = float(
            rospy.get_param(
                "~direction_epsilon",
                0.04
            )
        )

        # 人短暂消失时保留轨迹
        self.track_timeout = float(
            rospy.get_param(
                "~track_timeout",
                1.0
            )
        )

        # stop输出频率
        self.publish_rate = float(
            rospy.get_param(
                "~publish_rate",
                10.0
            )
        )

        # 独立限制模型输入频率，相机回调仍只缓存最新帧。
        self.inference_rate = float(rospy.get_param("~inference_rate", 10.0))
        if not math.isfinite(self.inference_rate) or self.inference_rate <= 0:
            raise ValueError("~inference_rate must be finite and greater than zero")

        # 最近一次检测到挥手后，连续无挥手的复位时间。
        self.stop_hold_seconds = float(rospy.get_param(
            "~stop_hold_seconds", rospy.get_param("~stop_timeout", 10.0)))
        if not math.isfinite(self.stop_hold_seconds) or self.stop_hold_seconds <= 0:
            raise ValueError("~stop_hold_seconds must be finite and greater than zero")

        # ====================================================
        # Load YOLO
        # ====================================================

        rospy.loginfo(
            "Loading model: %s",
            self.model_name
        )

        self.model = YOLO(
            self.model_name
        )

        if self.model.task != "pose":

            raise RuntimeError(
                "Please use a YOLO pose model."
            )

        # ====================================================
        # GPU
        # ====================================================

        if torch.cuda.is_available():

            rospy.loginfo(
                "Using GPU: %s",
                torch.cuda.get_device_name(0)
            )

        else:

            if str(self.model_name).lower().endswith(".engine"):
                raise RuntimeError("TensorRT engine requires an available CUDA GPU")

            rospy.logwarn(
                "CUDA unavailable. Using CPU."
            )

            self.device = "cpu"

        # ====================================================
        # Per-hand wave states
        #
        # key = (track_id, hand)
        # value = incremental vertical round-trip state
        # ====================================================

        self.hand_states = {}

        self.last_seen = {}

        self.triggered = False

        self.active_until = 0.0

        # ====================================================
        # Thread/latest frame
        # ====================================================

        self.lock = threading.Lock()

        self.event = threading.Event()

        self.pending_msg = None

        # Display-only state: never feeds recognition or vehicle control.
        self.display_lock = threading.Lock()
        self.interaction_state = None
        self.last_voice_command = None
        self.last_voice_received = None
        self.last_wave_detected = None
        self.display_command_timeout = float(rospy.get_param("~display_command_timeout", 3.0))
        if not math.isfinite(self.display_command_timeout) or self.display_command_timeout <= 0:
            raise ValueError("~display_command_timeout must be finite and greater than zero")

        # ====================================================
        # FPS
        # ====================================================

        self.fps = 0.0

        # ====================================================
        # Publishers
        # ====================================================

        self.persons_pub = rospy.Publisher(
            "/yolo_pose/persons",
            PersonPoseArray,
            queue_size=1
        )

        self.image_pub = rospy.Publisher(
            "/yolo_pose/image",
            Image,
            queue_size=1
        )

        self.stop_pub = rospy.Publisher(
            "/pose_stop",
            Bool,
            queue_size=1,
            latch=True
        )

        self.stop_pub.publish(
            Bool(data=False)
        )

        # ====================================================
        # Subscriber
        # ====================================================

        self.interaction_state_sub = rospy.Subscriber(
            "/interaction/state", Int32, self.interaction_state_callback,
            queue_size=1
        )
        self.voice_command_sub = rospy.Subscriber(
            "/voice/command", String, self.voice_command_callback,
            queue_size=10
        )
        self.voice_stop_sub = rospy.Subscriber(
            "/voice_stop", Bool, self.voice_event_callback,
            callback_args="STOP", queue_size=10
        )
        self.voice_go_sub = rospy.Subscriber(
            "/voice_go", Bool, self.voice_event_callback,
            callback_args="GO", queue_size=10
        )

        self.image_sub = rospy.Subscriber(
            "/camera/color/image_raw",
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2**24
        )

        rospy.loginfo(
            "Node ready."
        )

        rospy.loginfo(
            "ROI = LEFT HALF"
        )

        rospy.loginfo(
            "/pose_stop: false=no wave, true=wave"
        )


    # ========================================================
    # Camera callback
    # ========================================================

    def interaction_state_callback(self, msg):
        # This latched state changes only on interaction events; do not expire it.
        with self.display_lock:
            self.interaction_state = msg.data if msg.data in (0, 1, 2) else None

    def voice_command_callback(self, msg):
        # Match the same exact stop/go strings consumed by the state machine.
        if msg.data in ("stop", "go"):
            with self.display_lock:
                self.last_voice_command = msg.data.upper()
                self.last_voice_received = time.monotonic()

    def voice_event_callback(self, msg, command):
        if msg.data:
            with self.display_lock:
                self.last_voice_command = command
                self.last_voice_received = time.monotonic()

    def image_callback(self, msg):

        with self.lock:

            self.pending_msg = msg

        self.event.set()


    # ========================================================
    # YOLO inference
    # ========================================================

    def infer(self, roi):

        return self.model.track(

            source=roi,

            persist=True,

            tracker=self.tracker_path,

            device=self.device,

            imgsz=self.imgsz,

            conf=self.conf,

            iou=self.iou,

            max_det=self.max_det,

            quantize=(16 if str(self.device).lower() != "cpu" else 32),

            verbose=False

        )[0]


    # ========================================================
    # Body scale
    # ========================================================

    def body_scale(self, person):

        kp = person.keypoints

        conf = person.keypoint_confidence

        if len(kp) < 17 or len(conf) < 17:

            return None

        # ----------------------------------------------------
        # shoulder width
        # ----------------------------------------------------

        shoulder_width = 0.0

        if (
            conf[LEFT_SHOULDER]
            >= self.keypoint_threshold
            and
            conf[RIGHT_SHOULDER]
            >= self.keypoint_threshold
        ):

            ls = kp[
                LEFT_SHOULDER
            ]

            rs = kp[
                RIGHT_SHOULDER
            ]

            shoulder_width = math.hypot(
                ls.x - rs.x,
                ls.y - rs.y
            )

        # ----------------------------------------------------
        # torso height
        # ----------------------------------------------------

        torso = 0.0

        if (
            conf[LEFT_SHOULDER]
            >= self.keypoint_threshold
            and
            conf[RIGHT_SHOULDER]
            >= self.keypoint_threshold
            and
            conf[LEFT_HIP]
            >= self.keypoint_threshold
            and
            conf[RIGHT_HIP]
            >= self.keypoint_threshold
        ):

            shoulder_x = (
                kp[LEFT_SHOULDER].x
                +
                kp[RIGHT_SHOULDER].x
            ) / 2.0

            shoulder_y = (
                kp[LEFT_SHOULDER].y
                +
                kp[RIGHT_SHOULDER].y
            ) / 2.0

            hip_x = (
                kp[LEFT_HIP].x
                +
                kp[RIGHT_HIP].x
            ) / 2.0

            hip_y = (
                kp[LEFT_HIP].y
                +
                kp[RIGHT_HIP].y
            ) / 2.0

            torso = math.hypot(
                shoulder_x - hip_x,
                shoulder_y - hip_y
            )

        # 重叠时可能只露出一侧肩、髋，不要求双肩同时可见。
        side_torsos = []
        for shoulder, hip in ((LEFT_SHOULDER, LEFT_HIP),
                              (RIGHT_SHOULDER, RIGHT_HIP)):
            if (conf[shoulder] >= self.keypoint_threshold
                    and conf[hip] >= self.keypoint_threshold):
                side_torsos.append(math.hypot(
                    kp[shoulder].x - kp[hip].x,
                    kp[shoulder].y - kp[hip].y))
        scale = max([shoulder_width, torso] + side_torsos)
        if scale < 20.0:
            # 最后使用人体框高度；被遮挡的手腕仍不会用于识别。
            scale = 0.35 * max(0.0, person.bbox[3] - person.bbox[1])
        return scale if scale >= 20.0 else None


    # ========================================================
    # Save hand trajectory
    # ========================================================

    def update_hand(
        self,
        person,
        track_id,
        side,
        shoulder_index,
        wrist_index,
        now
    ):

        kp = person.keypoints

        conf = (
            person.keypoint_confidence
        )

        if (
            len(kp) < 17
            or
            len(conf) < 17
        ):

            return False

        if (
            conf[shoulder_index]
            <
            self.keypoint_threshold
            or
            conf[wrist_index]
            <
            self.keypoint_threshold
        ):

            return False

        scale = self.body_scale(
            person
        )

        if scale is None:

            return False

        shoulder = kp[
            shoulder_index
        ]

        wrist = kp[
            wrist_index
        ]

        # ====================================================
        # Relative wrist position to shoulder
        # normalized by body scale
        # ====================================================

        relative_x = (
            wrist.x
            -
            shoulder.x
        ) / scale

        relative_y = (
            wrist.y
            -
            shoulder.y
        ) / scale

        return self.advance_hand_state(
            (track_id, side), now, relative_x, relative_y)

    def advance_hand_state(self, key, now, x, y):
        """每个有效采样推进一次；完成往返只产生一次事件，不重放旧轨迹。"""
        if not all(math.isfinite(v) for v in (now, x, y)):
            self.hand_states.pop(key, None)
            return False
        if y > self.hand_height_margin:
            self.hand_states.pop(key, None)
            return False

        point = (now, x, y)
        state = self.hand_states.get(key)
        if state is not None:
            gap = now - state['last_time']
            # 重复或乱序点不能算作新的运动证据。
            if gap <= 0:
                return False
            if gap > min(self.gesture_max_gap, self.track_timeout):
                state = None
        if state is None:
            self.hand_states[key] = {
                'phase': 'arming', 'last_time': now,
            }
            return False
        state['last_time'] = now

        # 连续两个有效点进入范围后才建立起点；不使用入场抬手位移。
        if state['phase'] == 'arming':
            self.start_hand_motion(state, point)
            return False
        if now - state['points'][0][0] > self.window_seconds:
            self.start_hand_motion(state, point)
            return False

        points = state['points']
        points.append(point)
        i = len(points) - 1
        direction = state['direction']
        reversal = max(self.direction_epsilon, self.min_amplitude * 0.25)
        if direction == 0:
            delta = y - points[state['anchor']][2]
            if abs(delta) < reversal:
                # 静止等待不占用动作时间窗；保留已开始积累的小幅位移。
                if max(p[2] for p in points) - min(p[2] for p in points) < self.direction_epsilon * 0.25:
                    self.start_hand_motion(state, point)
                return False
            state['direction'] = 1 if delta > 0 else -1
            state['extreme'] = i
        elif direction * (y - points[state['extreme']][2]) > 0:
            state['extreme'] = i
        elif direction * (points[state['extreme']][2] - y) >= reversal:
            # 第一段不合格则本次候选作废，不能把跳点当成完整一段。
            if not self.hand_segment_valid(state):
                self.start_hand_motion(state, point)
                return False
            state['completed'] += 1
            state['anchor'] = state['extreme']
            state['extreme'] = i
            state['direction'] = -direction
            state['phase'] = 'returning'

        if state['completed'] + 1 < self.min_motion_segments:
            if self.hand_segment_valid(state):
                state['phase'] = 'waiting_reversal'
            return False
        if not self.hand_segment_valid(state):
            return False
        if now - points[0][0] + 1e-9 < self.min_duration:
            return False
        xs = [p[1] for p in points]
        ys = [p[2] for p in points]
        vertical = max(ys) - min(ys)
        horizontal = max(xs) - min(xs)
        valid = vertical >= self.vertical_ratio * max(horizontal, 0.05)
        # 无论通过还是方向不符，消费本次动作；旧动作不能刷新 stop。
        self.start_hand_motion(state, point)
        return valid

    @staticmethod
    def start_hand_motion(state, point):
        state.update(phase='first_motion', points=[point], anchor=0,
                     extreme=0, direction=0, completed=0, last_time=point[0])

    def hand_segment_valid(self, state):
        points = state['points'][state['anchor']:state['extreme'] + 1]
        if len(points) < self.min_segment_samples:
            return False
        amplitude = abs(points[-1][2] - points[0][2])
        duration = points[-1][0] - points[0][0]
        steps = sum((b[2] - a[2]) * state['direction'] >=
                    self.direction_epsilon * 0.25
                    for a, b in zip(points, points[1:]))
        return (amplitude + 1e-9 >= self.min_amplitude
                and duration + 1e-9 >= self.min_segment_duration
                and steps >= self.min_segment_samples - 1)


    # ========================================================
    # Evaluate all persons for waving
    # ========================================================

    def detect_waves(
        self,
        persons_msg
    ):

        now = (
            time.monotonic()
        )

        wave_detected = False

        for person in (
            persons_msg.persons
        ):

            track_id = (
                person.track_id
            )

            # ByteTrack not confirmed
            if track_id < 0:

                continue

            self.last_seen[
                track_id
            ] = now

            left_wave = self.update_hand(

                person,

                track_id,

                "left",

                LEFT_SHOULDER,

                LEFT_WRIST,

                now

            )

            right_wave = self.update_hand(

                person,

                track_id,

                "right",

                RIGHT_SHOULDER,

                RIGHT_WRIST,

                now

            )

            if (
                left_wave
                or
                right_wave
            ):

                rospy.loginfo(
                    "WAVE DETECTED: track_id=%d hand=%s",
                    track_id,
                    "left"
                    if left_wave
                    else "right"
                )

                wave_detected = True

        # ====================================================
        # Remove expired tracks
        # ====================================================

        expired = [

            track_id

            for track_id,
            last_time

            in self.last_seen.items()

            if (
                now
                -
                last_time
                >
                self.track_timeout
            )

        ]

        for track_id in expired:

            self.last_seen.pop(
                track_id,
                None
            )

            self.hand_states.pop(
                (
                    track_id,
                    "left"
                ),
                None
            )

            self.hand_states.pop(
                (
                    track_id,
                    "right"
                ),
                None
            )

        return wave_detected


    # ========================================================
    # Process image
    # ========================================================

    def process(self, msg):

        # ====================================================
        # ROS -> OpenCV
        # ====================================================

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding="bgr8"
        )

        height, width = (
            frame.shape[:2]
        )

        # ====================================================
        # LEFT HALF ROI
        # ====================================================

        detection_width = (
            width // 2
        )

        roi = np.ascontiguousarray(
            frame[
                :,
                :detection_width
            ]
        )

        # ====================================================
        # YOLO Pose + ByteTrack
        # ====================================================

        start = (
            time.perf_counter()
        )

        result = self.infer(
            roi
        )

        elapsed = (
            time.perf_counter()
            -
            start
        )

        if elapsed > 0:

            current_fps = (
                1.0
                /
                elapsed
            )

            if self.fps == 0:

                self.fps = (
                    current_fps
                )

            else:

                self.fps = (
                    0.9
                    *
                    self.fps
                    +
                    0.1
                    *
                    current_fps
                )

        # ====================================================
        # Build PersonPoseArray
        # ====================================================

        persons_msg = (
            PersonPoseArray()
        )

        persons_msg.header = (
            msg.header
        )

        persons_msg.image_width = (
            width
        )

        persons_msg.image_height = (
            height
        )

        boxes = (
            result.boxes
        )

        count = (
            len(boxes)
            if boxes is not None
            else 0
        )

        if (
            count > 0
            and
            result.keypoints is not None
        ):

            bbox = (
                boxes.xyxy
                .cpu()
                .numpy()
            )

            scores = (
                boxes.conf
                .cpu()
                .numpy()
            )

            keypoints_xy = (
                result.keypoints.xy
                .cpu()
                .numpy()
            )

            if (
                result.keypoints.conf
                is not None
            ):

                keypoints_conf = (
                    result.keypoints.conf
                    .cpu()
                    .numpy()
                )

            else:

                keypoints_conf = (
                    np.zeros(
                        (
                            count,
                            17
                        ),
                        dtype=np.float32
                    )
                )

            if boxes.id is not None:

                track_ids = (
                    boxes.id
                    .int()
                    .cpu()
                    .numpy()
                )

            else:

                track_ids = (
                    np.full(
                        count,
                        -1,
                        dtype=np.int32
                    )
                )

            # =================================================
            # Person loop
            # =================================================

            for i in range(
                count
            ):

                person = (
                    PersonPose()
                )

                if (
                    i
                    <
                    len(track_ids)
                ):

                    person.track_id = int(
                        track_ids[i]
                    )

                else:

                    person.track_id = -1

                person.confidence = float(
                    scores[i]
                )

                person.bbox = [
                    float(
                        bbox[i][0]
                    ),
                    float(
                        bbox[i][1]
                    ),
                    float(
                        bbox[i][2]
                    ),
                    float(
                        bbox[i][3]
                    )
                ]

                # =============================================
                # 17 keypoints
                # =============================================

                for k in range(
                    17
                ):

                    x = float(
                        keypoints_xy[i][k][0]
                    )

                    y = float(
                        keypoints_xy[i][k][1]
                    )

                    kp_conf = float(
                        keypoints_conf[i][k]
                    )

                    # =========================================
                    # Validate keypoint
                    # =========================================

                    if (
                        not np.isfinite(x)
                        or
                        not np.isfinite(y)
                        or
                        x < 0
                        or
                        x
                        >=
                        detection_width
                        or
                        y < 0
                        or
                        y >= height
                    ):

                        x = 0.0
                        y = 0.0
                        kp_conf = 0.0

                    point = (
                        Point32()
                    )

                    point.x = x
                    point.y = y

                    # still 2D
                    point.z = 0.0

                    person.keypoints.append(
                        point
                    )

                    person.keypoint_confidence.append(
                        max(
                            0.0,
                            min(
                                1.0,
                                kp_conf
                            )
                        )
                    )

                persons_msg.persons.append(
                    person
                )

        # ====================================================
        # Publish persons
        # ====================================================

        self.persons_pub.publish(
            persons_msg
        )

        # ====================================================
        # Wave recognition
        # ====================================================

        # pose_stop=true 期间仍检测挥手，以便刷新十秒倒计时。
        wave = self.detect_waves(persons_msg)
        if wave:
            # Display the actual detection event, not the ten-second control hold.
            with self.display_lock:
                self.last_wave_detected = time.monotonic()
        stop_value = self.update_stop(wave)

        self.stop_pub.publish(
            Bool(
                data=bool(stop_value)
            )
        )

        rospy.loginfo_throttle(
            1.0,
            "Persons=%d FPS=%.1f stop=%d",
            len(
                persons_msg.persons
            ),
            self.fps,
            stop_value
        )

        # ====================================================
        # Visualization
        # ====================================================

        self.publish_image(
            frame,
            persons_msg,
            detection_width,
            msg,
            stop_value
        )


    # ========================================================
    # Visualization
    # ========================================================

    def publish_image(
        self,
        frame,
        persons_msg,
        detection_width,
        original_msg,
        stop_value
    ):

        if (
            self.image_pub.get_num_connections()
            ==
            0
        ):

            return

        annotated = (
            frame.copy()
        )

        overlay = (
            annotated[
                :,
                :detection_width
            ]
        )

        for person in (
            persons_msg.persons
        ):

            x1 = int(
                person.bbox[0]
            )

            y1 = int(
                person.bbox[1]
            )

            x2 = int(
                person.bbox[2]
            )

            y2 = int(
                person.bbox[3]
            )

            cv2.rectangle(
                overlay,
                (
                    x1,
                    y1
                ),
                (
                    x2,
                    y2
                ),
                (
                    0,
                    200,
                    0
                ),
                2
            )

            points = [

                (
                    int(p.x),
                    int(p.y)
                )

                for p
                in person.keypoints

            ]

            visible = [

                c
                >=
                self.keypoint_threshold

                for c
                in person.keypoint_confidence

            ]

            for a, b in (
                SKELETON
            ):

                if (
                    visible[a]
                    and
                    visible[b]
                ):

                    cv2.line(
                        overlay,
                        points[a],
                        points[b],
                        (
                            0,
                            200,
                            255
                        ),
                        2,
                        cv2.LINE_AA
                    )

            for point, valid in zip(
                points,
                visible
            ):

                if valid:

                    cv2.circle(
                        overlay,
                        point,
                        3,
                        (
                            255,
                            100,
                            0
                        ),
                        -1,
                        cv2.LINE_AA
                    )

            text = (
                "ID {} {:.2f}".format(
                    person.track_id,
                    person.confidence
                )
            )

            cv2.putText(
                overlay,
                text,
                (
                    x1,
                    max(
                        20,
                        y1 - 8
                    )
                ),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (
                    0,
                    255,
                    0
                ),
                2,
                cv2.LINE_AA
            )

        # ====================================================
        # ROI line
        # ====================================================

        cv2.line(
            annotated,
            (
                detection_width,
                0
            ),
            (
                detection_width,
                annotated.shape[0]
            ),
            (
                0,
                255,
                255
            ),
            2
        )

        # ====================================================
        # Voice/pose interaction status (independent of dynamic obstacle stops)
        # ====================================================

        self.draw_interaction_status(annotated, detection_width, stop_value)


        # ====================================================
        # Manual ROS image
        # ====================================================

        annotated = np.ascontiguousarray(
            annotated,
            dtype=np.uint8
        )

        h, w, channels = (
            annotated.shape
        )

        output = Image()

        output.header = (
            original_msg.header
        )

        output.height = h

        output.width = w

        output.encoding = (
            "bgr8"
        )

        output.is_bigendian = 0

        output.step = (
            w
            *
            channels
        )

        output.data = (
            annotated.tobytes()
        )

        self.image_pub.publish(
            output
        )


    def draw_interaction_status(self, image, detection_width, pose_stop):
        """Draw accepted interaction STOP and separate recognition indicators."""
        with self.display_lock:
            now = time.monotonic()
            state = self.interaction_state
            voice = self.last_voice_command if (
                self.last_voice_received is not None and
                0 <= now - self.last_voice_received < self.display_command_timeout
            ) else None
            recent_wave = bool(pose_stop) and (
                self.last_wave_detected is not None and
                0 <= now - self.last_wave_detected < self.display_command_timeout
            )

        red, green, unknown = (0, 0, 255), (0, 255, 0), (190, 190, 190)
        white = (255, 255, 255)
        stop_text = "STOP: ?" if state is None else "STOP: {}".format(int(state == 2))
        stop_color = unknown if state is None else (red if state == 2 else green)
        voice_text = "VOICE: {}".format(voice or "NONE")
        voice_color = white if voice is None else (red if voice == "STOP" else green)
        rows = (
            (stop_text, stop_color),
            (voice_text, voice_color),
            ("POSE: WAVE" if recent_wave else "POSE: NONE", red if recent_wave else white),
        )

        height, width = image.shape[:2]
        margin = max(2, min(18, width // 32, height // 24))
        # Keep all text on the right, outside the left-half recognition overlay.
        left = min(width - 1, max(detection_width, width // 2))
        available = max(1, width - left - 2 * margin)
        font = cv2.FONT_HERSHEY_SIMPLEX
        thickness = 3
        top = margin
        for text, color in rows:
            scale = 1.25  # Previous STOP font was 1.0, thickness 2.
            (text_width, _), _ = cv2.getTextSize(text, font, scale, thickness)
            if text_width > available:
                scale *= max(1, available - 2 * thickness) / float(text_width)
            (text_width, text_height), baseline = cv2.getTextSize(text, font, scale, thickness)
            position = (max(left + margin, width - margin - text_width), top + text_height)
            # Dark outline keeps the larger lettering legible over camera detail.
            cv2.putText(image, text, position, font, scale, (0, 0, 0), thickness + 3, cv2.LINE_AA)
            cv2.putText(image, text, position, font, scale, color, thickness, cv2.LINE_AA)
            top += text_height + baseline + margin


    def update_stop(self, wave=False, now=None):
        """最近一次挥手后的十秒内输出 1，超时自动复位。"""
        if now is None:
            now = time.monotonic()
        if wave:
            self.active_until = now + self.stop_hold_seconds
        self.triggered = now < self.active_until
        return int(self.triggered)


    # ========================================================
    # Run
    # ========================================================

    def run(self):

        inference_period = 1.0 / self.inference_rate
        next_inference = 0.0

        publish_period = 1.0 / self.publish_rate
        next_publish = 0.0

        while not rospy.is_shutdown():

            with self.lock:

                msg = None
                now = time.monotonic()
                if now >= next_inference:
                    # 到期时只取最新帧；无图像时也推进期限，避免空转。
                    msg = self.pending_msg
                    self.pending_msg = None
                    next_inference = now + inference_period

            if msg is not None:

                try:

                    self.process(
                        msg
                    )

                except Exception as exc:

                    rospy.logerr_throttle(
                        2.0,
                        "Processing failed: %s",
                        exc
                    )

                    rospy.logdebug(
                        traceback.format_exc()
                    )

            # stop 与推理各自计时，避免两个限频器叠加导致跳帧。
            now = time.monotonic()
            if now >= next_publish:
                self.stop_pub.publish(Bool(data=bool(self.update_stop())))
                next_publish = now + publish_period

            remaining = min(next_inference, next_publish) - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)



if __name__ == "__main__":

    try:

        node = (
            PoseWaveStopNode()
        )

        node.run()

    except rospy.ROSInterruptException:

        pass

    except Exception as exc:

        rospy.logfatal(
            "Node failed: %s",
            exc
        )

        raise
