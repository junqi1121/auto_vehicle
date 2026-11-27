#!/usr/bin/env python3
import json
import queue
import threading
import time
from pathlib import Path
import rospy
import rospkg
from std_msgs.msg import String
from voice_command_ros.core import SpeechRecognizer, IntentRecognizer, microphone_sentences


class VoiceNode:
    def __init__(self):
        root = Path(rospkg.RosPack().get_path('voice_command_ros')).parents[1] / '.voice_runtime'
        self.intent = IntentRecognizer(
            endpoint=rospy.get_param('~endpoint', '') or None,
            backend=rospy.get_param('~semantic_backend', 'local'),
            model=rospy.get_param('~semantic_model', '') or None,
            timeout=rospy.get_param('~semantic_timeout', None),
            api_key_env=rospy.get_param('~api_key_env', 'DASHSCOPE_API_KEY'))
        self.asr = SpeechRecognizer(rospy.get_param('~asr_model', str(root /
            'models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17')))
        rospy.loginfo('Semantic backend=%s, model=%s', self.intent.backend, self.intent.model)
        if self.intent.backend == 'local':
            rospy.loginfo('Waiting for local Qwen model...')
        else:
            rospy.loginfo('Cloud configuration ready; authentication checked on first request.')
        self.intent.wait_ready(should_stop=rospy.is_shutdown)
        self.pending = queue.Queue(maxsize=1)
        self.max_age = float(rospy.get_param('~max_command_age', 8.0))
        self.text_pub = rospy.Publisher('/voice/text', String, queue_size=5)
        self.command_pub = rospy.Publisher('/voice/command', String, queue_size=1, latch=False)
        self.result_pub = rospy.Publisher('/voice/result', String, queue_size=5)
        self.text_sub = rospy.Subscriber('/voice/text_input', String,
            lambda msg: self.enqueue(('text', msg.data, time.monotonic())), queue_size=1)
        if rospy.get_param('~microphone', True):
            self.device = rospy.get_param('~audio_device', 'plughw:CARD=WEBCAM,DEV=0')
            self.vad = str(root / 'models/silero_vad.onnx')
            self.capture_stop = threading.Event()
            self.capture_thread = threading.Thread(target=self.capture, daemon=True)
            rospy.on_shutdown(self.close_microphone)
            self.capture_thread.start()
        rospy.loginfo('Voice ready: /voice/text_input or C270 microphone -> /voice/command')

    def enqueue(self, item):
        try:
            self.pending.put_nowait(item)
        except queue.Full:
            # 保留最新完整语句，避免识别任务落后时积压旧指令。
            try:
                self.pending.get_nowait()
            except queue.Empty:
                pass
            try:
                self.pending.put_nowait(item)
            except queue.Full:
                pass

    def capture(self):
        try:
            for samples, stamp in microphone_sentences(self.device, self.vad, self.capture_stop.is_set):
                self.enqueue(('audio', samples, stamp))
        except Exception as exc:
            rospy.logerr('Microphone failed: %s', exc)
            rospy.signal_shutdown('Microphone failure')

    def close_microphone(self):
        self.capture_stop.set()
        if threading.current_thread() is not self.capture_thread:
            self.capture_thread.join(timeout=3)

    def run(self):
        while not rospy.is_shutdown():
            try:
                kind, value, stamp = self.pending.get(timeout=0.2)
            except queue.Empty:
                continue
            if time.monotonic() - stamp > self.max_age:
                continue
            try:
                text = self.asr.recognize(value) if kind == 'audio' else value
                if not text.strip():
                    continue
                self.text_pub.publish(String(data=text))
                command = self.intent.recognize(text)
                diagnostic = self.intent.last_diagnostic
                if diagnostic.get('status') in ('output_truncated', 'invalid_label'):
                    rospy.logwarn('Semantic output rejected: %s',
                                  json.dumps(diagnostic, ensure_ascii=False))
                age = time.monotonic() - stamp
                if age > self.max_age:
                    rospy.logwarn('Discarding stale voice result (%.2fs): %s', age, text)
                    continue
                self.result_pub.publish(String(data=json.dumps(
                    {'text': text, 'command': command, 'latency_s': round(age, 3),
                     'semantic': diagnostic}, ensure_ascii=False)))
                self.command_pub.publish(String(data=command))
                rospy.loginfo('Voice: %s -> %s (%.2fs)', text, command, age)
            except Exception as exc:
                rospy.logerr('Voice recognition failed (no command published): %s', exc)


if __name__ == '__main__':
    rospy.init_node('voice_command')
    VoiceNode().run()
