#!/usr/bin/env python3
import argparse
import json
import time
from pathlib import Path
from voice_command_ros.core import SpeechRecognizer, IntentRecognizer

parser = argparse.ArgumentParser()
source = parser.add_mutually_exclusive_group(required=True)
source.add_argument('--text')
source.add_argument('--wav', type=Path)
source.add_argument('--suite', action='store_true')
parser.add_argument('--asr-model', type=Path, default=Path(__file__).resolve().parents[3] /
                    '.voice_runtime/models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17')
parser.add_argument('--backend', choices=['local', 'dashscope'], default='local')
parser.add_argument('--endpoint', help='Local server root or cloud base URL ending in /v1')
parser.add_argument('--model')
parser.add_argument('--timeout', type=float)
parser.add_argument('--api-key-env', default='DASHSCOPE_API_KEY')
args = parser.parse_args()
intent = IntentRecognizer(args.endpoint, timeout=args.timeout, backend=args.backend,
                          model=args.model, api_key_env=args.api_key_env)
if args.suite:
    cases = [('前进。', 'forward'), ('后退。', 'backward'), ('，向后退。', 'backward'),
             ('往前走。', 'forward'), ('我想往前走一下', 'forward'), ('往左边挪一点', 'left'),
             ('请往右走', 'right'), ('往后退一点', 'backward'),
             ('停下', 'stop'), ('别再往前走了', 'stop'),
             ('不要向左，往右走', 'right'), ('不要前进', 'unknown'),
             ('为什么向左走？', 'unknown'), ('先向左再前进', 'unknown'),
             ('去那边', 'unknown'), ('今天天气怎么样', 'unknown'),
             ('向前走半米', 'unknown'), ('他说向前走', 'unknown'),
             ('向右转90度', 'unknown'), ('向后走三秒', 'unknown'),
             ('先后退，然后右转', 'unknown'), ('能不能告诉我为什么要前进', 'unknown'),
             ('请向左移动', 'left'), ('别动了', 'stop'),
             ('不要向左往右走。', 'right'), ('不要向后往前走', 'forward'),
             ('她说向右走', 'unknown'), ('不要往前往后退', 'backward'),
             ('向左走。', 'left'), ('停止。', 'stop'),
             ('不要停车', 'unknown'), ('别停', 'unknown'), ('不用停车', 'unknown'),
             ('继续走', 'unknown'), ('继续向前走', 'forward'),
             ('别再走了', 'stop'), ('不要停下来，往后退', 'backward'),
             ('走', 'go'), ('出发', 'go'), ('走。', 'go'), ('出发！', 'go'),
             ('走吧', 'go'), ('出发吧', 'go'), ('我们出发吧', 'go'),
             ('向前走', 'forward'), ('往左走', 'left'),
             ('不要出发', 'unknown'), ('先别出发', 'unknown'),
             ('现在出发吗？', 'unknown'), ('他说出发', 'unknown'),
             ('先出发再左转', 'unknown'), ('出发三秒', 'unknown')]
    failures = 0
    for text, expected in cases:
        start = time.monotonic()
        result = intent.recognize(text)
        ok = result == expected
        failures += not ok
        print(json.dumps(dict(text=text, expected=expected, actual=result, passed=ok,
                             seconds=round(time.monotonic()-start, 3),
                             semantic=intent.last_diagnostic), ensure_ascii=False), flush=True)
    raise SystemExit(1 if failures else 0)
start = time.monotonic()
text = args.text
if args.wav:
    text = SpeechRecognizer(args.asr_model).recognize_file(args.wav)
print(json.dumps({'text': text, 'command': intent.recognize(text),
                  'semantic': intent.last_diagnostic,
                  'seconds': round(time.monotonic()-start, 3)}, ensure_ascii=False))
