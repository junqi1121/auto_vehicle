"""Smoke-check the supplied pose weights and optional TensorRT engine."""
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
from ultralytics import YOLO

root = Path(os.environ['PROJECT_ROOT'])
package = root / 'yolo_ws/src/yolo_pose_ros'
results = []
for suffix in ('pt', 'engine'):
    start = time.monotonic()
    item = {'format': suffix}
    try:
        if suffix == 'engine':
            if 'bool' not in np.__dict__:
                np.bool = np.bool_
            sys.path.append('/usr/lib/python3.8/dist-packages')
        model = YOLO(str(package / ('models/yolo26n-pose.' + suffix)))
        assert model.task == 'pose', model.task
        for _ in range(2):
            result = model.track(
                source=np.zeros((640, 640, 3), dtype=np.uint8), device=0,
                imgsz=640, tracker=str(package / 'config/bytetrack_occlusion.yaml'),
                persist=True, quantize=16, verbose=False)[0]
            assert result.keypoints is not None
            assert result.keypoints.data.shape[-2:] == (17, 3)
        item.update(passed=True, keypoint_shape=list(result.keypoints.data.shape))
    except Exception as exc:
        item.update(passed=False, error=str(exc))
    item['seconds'] = round(time.monotonic() - start, 3)
    results.append(item)
    print(json.dumps(item, ensure_ascii=False), flush=True)
path = root / '.runtime/logs/model-results.json'
path.write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')
if not results[0]['passed']:
    raise SystemExit(1)
