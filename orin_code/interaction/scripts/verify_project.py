"""Exercise the actual camera, ROS topics, microphone launch, and local ASR/LLM.

Run through ./project.sh ros yolo_ws/.voice_runtime/venv/bin/python scripts/verify_project.py.
Uses a private ROS master and cleans up only the processes started here.
"""
import argparse
import json
import os
from pathlib import Path
import queue
import signal
import socket
import subprocess
import time
import xmlrpc.client

root = Path(os.environ['PROJECT_ROOT'])
parser = argparse.ArgumentParser(description=__doc__)
mode = parser.add_mutually_exclusive_group()
mode.add_argument('--pose-only', action='store_true')
mode.add_argument('--voice-only', action='store_true')
options = parser.parse_args()
logs_dir = root / '.runtime/logs'
result_name = ('integration-pose-results.json' if options.pose_only else
               'integration-voice-results.json' if options.voice_only else
               'integration-results.json')
entry = str(root / 'project.sh')
processes = []
handles = []
results = []
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11317'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)


def record(name, **data):
    item = dict(name=name, **data)
    results.append(item)
    print(json.dumps(item, ensure_ascii=False), flush=True)
    (logs_dir / result_name).write_text(
        json.dumps(results, ensure_ascii=False, indent=2) + '\n')


def start(name, args):
    handle = (logs_dir / (name + '.log')).open('w')
    handles.append(handle)
    process = subprocess.Popen([entry] + args, cwd=str(root), stdout=handle,
                               stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)


try:
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 11317))
    master = start('verify-roscore', ['ros', 'roscore', '-p', '11317'])
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        try:
            if xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/probe')[0] == 1:
                break
        except OSError:
            pass
        if master.poll() is not None:
            raise RuntimeError('Private ROS master exited; see verify-roscore.log')
        time.sleep(.2)
    else:
        raise RuntimeError('Private ROS master startup timed out')

    import rospy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, String
    from yolo_pose_ros.msg import PersonPoseArray
    rospy.init_node('project_verification', disable_signals=True)

    if not options.voice_only:
        pose = start('verify-pose', ['pose'])
        try:
            image = rospy.wait_for_message('/camera/color/image_raw', Image, timeout=90)
            output = rospy.wait_for_message('/yolo_pose/image', Image, timeout=120)
            persons = rospy.wait_for_message('/yolo_pose/persons', PersonPoseArray, timeout=20)
            state = rospy.wait_for_message('/pose_stop', Bool, timeout=10)
            assert output.width == image.width and output.height == image.height
            assert persons.image_width == image.width and persons.image_height == image.height
            assert isinstance(state.data, bool)
            assert pose.poll() is None
            record('camera_and_pose', passed=True, width=image.width, height=image.height,
                   stop=state.data, persons=len(persons.persons))
        except Exception as exc:
            record('camera_and_pose', passed=False, error=str(exc))
        finally:
            stop(pose)
    if options.pose_only:
        raise SystemExit(1 if any(not item['passed'] for item in results) else 0)

    voice = start('verify-voice', ['voice'])
    received = queue.Queue()
    commands = queue.Queue()
    subscriber = rospy.Subscriber('/voice/result', String,
                                  lambda message: received.put(json.loads(message.data)))
    command_subscriber = rospy.Subscriber('/voice/command', String,
                                          lambda message: commands.put(message.data))
    publisher = rospy.Publisher('/voice/text_input', String, queue_size=1)
    deadline = time.monotonic() + 180
    while publisher.get_num_connections() == 0 and time.monotonic() < deadline:
        if voice.poll() is not None:
            raise RuntimeError('Voice launch exited; see verify-voice.log')
        time.sleep(.2)
    if publisher.get_num_connections() == 0:
        raise RuntimeError('Voice subscriber startup timed out')
    time.sleep(2)
    cases = [('走', 'go'), ('出发', 'go'),
             ('我想往前走一下', 'forward'), ('往左边挪一点', 'left'),
             ('不要向左，往右走', 'right'), ('往后退一点', 'backward'),
             ('请停下', 'stop'), ('今天天气怎么样', 'unknown')]
    for text, expected in cases:
        begin = time.monotonic()
        publisher.publish(String(data=text))
        deadline = time.monotonic() + 40
        while True:
            response = received.get(timeout=max(.1, deadline - time.monotonic()))
            if response['text'] == text:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Matching voice result timed out')
        record('ros_text', text=text, expected=expected, actual=response['command'],
               passed=response['command'] == expected,
               seconds=round(time.monotonic() - begin, 3))
    assert not commands.empty(), 'No /voice/command messages received'
    assert voice.poll() is None, 'Microphone-enabled launch exited'
    record('microphone_enabled_launch', passed=True)

    from voice_command_ros.core import SpeechRecognizer, IntentRecognizer
    runtime = root / 'yolo_ws/.voice_runtime'
    asr = SpeechRecognizer(runtime / 'models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17')
    intent = IntentRecognizer()
    for name, expected in [('forward', 'forward'), ('right', 'right'),
                           ('stop_polite', 'stop'), ('vad_right', 'right')]:
        begin = time.monotonic()
        text = asr.recognize_file(runtime / ('test_audio/' + name + '.wav'))
        command = intent.recognize(text)
        record('audio_to_command', audio=name, text=text, expected=expected, actual=command,
               passed=command == expected, seconds=round(time.monotonic() - begin, 3))

    with (logs_dir / 'semantic-suite.jsonl').open('w') as output, \
            (logs_dir / 'semantic-suite.stderr.log').open('w') as errors:
        suite = subprocess.run([entry, 'ros', str(runtime / 'venv/bin/python'),
                                str(root / 'yolo_ws/src/voice_command_ros/scripts/voice_test.py'),
                                '--suite'], cwd=str(root), stdout=output,
                               stderr=errors, timeout=300)
    record('extended_semantic_suite', passed=suite.returncode == 0, exit_code=suite.returncode)
except Exception as exc:
    record('integration_error', passed=False, error=str(exc))
finally:
    for process in reversed(processes):
        stop(process)
    for handle in handles:
        handle.close()
    if 'rospy' in globals():
        rospy.signal_shutdown('Verification finished')
    print('Verification processes cleaned up.', flush=True)
if any(not item['passed'] for item in results):
    raise SystemExit(1)
