"""不依赖 ROS、相机或模型的手势算法回归测试。"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np


def load_node():
    source = Path(__file__).resolve().parents[1] / 'scripts/yolo_pose_node.py'
    tree = ast.parse(source.read_text())
    tree.body = [item for item in tree.body
                 if isinstance(item, (ast.ClassDef, ast.Assign))]
    namespace = {'np': np, 'math': math}
    exec(compile(tree, str(source), 'exec'), namespace)
    node = namespace['PoseWaveStopNode'].__new__(namespace['PoseWaveStopNode'])
    node.min_duration = 0.35
    node.hold_seconds = 0.6
    node.min_amplitude = 0.15
    node.direction_epsilon = 0.04
    node.keypoint_threshold = 0.4
    node.hand_above_ratio = 0.45
    node.hand_height_margin = 0.50
    node.min_motion_segments = 2
    node.min_segment_samples = 3
    node.min_segment_duration = 0.15
    node.vertical_ratio = 1.5
    node.window_seconds = 1.5
    node.track_timeout = 1.0
    node.hand_states = {}
    node.gesture_max_gap = 0.35
    return node


class WaveTests(unittest.TestCase):
    def setUp(self):
        self.node = load_node()

    def feed(self, ys, xs=None, dt=0.1, start=0.0, key=(1, 'left')):
        if xs is None:
            xs = [0.0] * len(ys)
        return [self.node.advance_hand_state(key, start + i * dt, x, y)
                for i, (x, y) in enumerate(zip(xs, ys))]

    def test_five_point_round_trip_after_arming(self):
        for sign in (1, -1):
            self.node.hand_states.clear()
            # 第一个点确认入场，后五点构成往返，两段共享极值点。
            results = self.feed([sign*y for y in [0, 0, .09, .18, .09, 0]])
            self.assertEqual(results, [False]*5 + [True])

    def test_no_repeated_event_while_stationary(self):
        self.assertTrue(self.feed([0, 0, -.09, -.18, -.09, 0])[-1])
        self.assertFalse(any(self.feed([0]*30, start=.6)))
        self.assertTrue(any(self.feed([0, -.09, -.18, -.09, 0], start=3.6)))

    def test_raising_static_jitter_and_horizontal(self):
        for ys in ([.8, .6, .4, .3, .2, .1, 0, 0, 0],
                   [0]*10, [0, 0, -.02, .02, -.02, .02]):
            self.node.hand_states.clear()
            self.assertFalse(any(self.feed(ys)))
        self.node.hand_states.clear()
        self.assertFalse(any(self.feed([0, 0, -.09, -.18, -.09, 0],
                                       [0, 0, .2, .4, .2, 0])))

    def test_small_return_and_spike(self):
        for ys in ([0, 0, -.09, -.18, -.14, -.10],
                   [0, 0, 0, -.8, 0, 0, 0]):
            self.node.hand_states.clear()
            self.assertFalse(any(self.feed(ys)))

    def test_fast_motion_and_timeout(self):
        self.assertFalse(any(self.feed([0, 0, -.09, -.18, -.09, 0], dt=.01)))
        self.node.hand_states.clear()
        self.node.window_seconds = .3
        self.assertFalse(any(self.feed([0, 0, -.09, -.18, -.09, 0])))

    def test_occlusion_and_out_of_order(self):
        self.feed([0, 0, -.09, -.18])
        self.assertFalse(any(self.feed([-.09, 0, 0], start=.8)))
        self.node.hand_states.clear()
        self.feed([0, 0, -.09])
        self.assertFalse(self.node.advance_hand_state((1, 'left'), .2, 0, -.18))
        self.assertFalse(self.node.advance_hand_state((1, 'left'), .1, 0, -.18))
        self.assertEqual(len(self.node.hand_states[(1, 'left')]['points']), 2)

    def test_five_hz_and_epoch_time(self):
        for dt, start in ((.2, 0), (.1, 10**8)):
            self.node.hand_states.clear()
            self.assertTrue(self.feed([0, 0, -.09, -.18, -.09, 0],
                                      dt=dt, start=start)[-1])

    def test_hands_and_tracks_are_independent(self):
        self.feed([0, 0, -.09, -.18], key=(1, 'left'))
        for key in ((1, 'right'), (2, 'left')):
            self.assertFalse(any(self.feed([-.18, -.09, 0], start=.4, key=key)))
        self.assertTrue(self.feed([-.09, 0], start=.4, key=(1, 'left'))[-1])

    def test_configured_three_segments(self):
        self.node.min_motion_segments = 3
        self.assertFalse(any(self.feed([0, 0, -.09, -.18, -.09, 0])))
        self.assertTrue(self.feed([-.09, -.18], start=.6)[-1])

    def test_height_gate_and_invalid_points(self):
        self.feed([0, 0, -.09, -.18])
        self.assertFalse(self.feed([.6], start=.4)[0])
        self.assertNotIn((1, 'left'), self.node.hand_states)
        self.assertFalse(any(self.feed([-.09, 0], start=.5)))
        self.assertFalse(self.feed([float('nan')], start=.7)[0])
        self.assertNotIn((1, 'left'), self.node.hand_states)

    def test_update_hand_confidence_and_height(self):
        kp = [SimpleNamespace(x=0, y=0) for _ in range(17)]
        kp[5] = SimpleNamespace(x=50, y=100)
        kp[6] = SimpleNamespace(x=150, y=100)
        conf = [0.0] * 17
        conf[5] = conf[6] = conf[9] = .9
        person = SimpleNamespace(keypoints=kp, keypoint_confidence=conf,
                                 bbox=[0, 0, 200, 300])
        results = []
        for i, y in enumerate([100, 100, 91, 82, 91, 100]):
            kp[9] = SimpleNamespace(x=50, y=y)
            results.append(self.node.update_hand(person, 1, 'left', 5, 9, i*.1))
        self.assertTrue(results[-1])
        conf[9] = .1
        self.assertFalse(self.node.update_hand(person, 1, 'left', 5, 9, .6))

    def test_partially_occluded_body(self):
        points = [SimpleNamespace(x=0, y=0) for _ in range(17)]
        confidence = [0.0] * 17
        points[5] = SimpleNamespace(x=50, y=50)
        points[11] = SimpleNamespace(x=50, y=150)
        confidence[5] = confidence[11] = 0.9
        person = SimpleNamespace(keypoints=points,
                                 keypoint_confidence=confidence,
                                 bbox=[0, 0, 150, 300])
        self.assertEqual(self.node.body_scale(person), 100)
        confidence[11] = 0
        self.assertEqual(self.node.body_scale(person), 105)

    def test_stop_timeout_and_refresh(self):
        self.node.stop_hold_seconds = 10.0
        self.node.active_until = 0.0
        self.assertEqual(self.node.update_stop(now=100), 0)
        self.assertEqual(self.node.update_stop(wave=True, now=100), 1)
        self.assertEqual(self.node.update_stop(now=109.9), 1)
        self.assertEqual(self.node.update_stop(now=110), 0)
        self.assertFalse(self.node.triggered)
        self.assertEqual(self.node.update_stop(wave=True, now=120), 1)
        self.assertEqual(self.node.update_stop(wave=True, now=125), 1)
        self.assertEqual(self.node.update_stop(now=130), 1)
        self.assertEqual(self.node.update_stop(now=135), 0)


if __name__ == '__main__':
    unittest.main()
