#!/usr/bin/env python3
"""在运行设备上导出 FP16 姿态引擎，并验证关键点和跟踪接口。"""
import argparse
import os
import sys
import importlib.util
from pathlib import Path
import shutil

# 导出前先检查依赖，避免 Ultralytics 自动安装或下载。
os.environ["YOLO_AUTOINSTALL"] = "false"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--output-dir", type=Path,
                        default=Path(__file__).resolve().parents[1] / "models")
    parser.add_argument("--imgsz", type=int, default=640)
    args = parser.parse_args()
    if not args.model.is_file() or args.model.suffix != ".pt":
        parser.error("--model must be an existing .pt pose model")
    if args.imgsz <= 0 or args.imgsz % 32:
        parser.error("--imgsz must be a positive multiple of 32")

    if importlib.util.find_spec("tensorrt") is None:
        sys.path.append("/usr/lib/python%d.%d/dist-packages" % sys.version_info[:2])
    if importlib.util.find_spec("onnx") is None:
        raise RuntimeError("ONNX missing: install onnx==1.17.0 in yolo_ros before exporting")

    import torch
    import numpy as np
    # 引擎导出后的加载检查同样需要兼容 TensorRT 8.5。
    if "bool" not in np.__dict__:
        np.bool = np.bool_
    import tensorrt as trt
    import onnx
    from ultralytics import YOLO

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA GPU unavailable; export on the target Orin device")
    print("GPU:", torch.cuda.get_device_name(0), "TensorRT:", trt.__version__,
          "ONNX:", onnx.__version__)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    target = args.output_dir / args.model.name
    engine_path = target.with_suffix(".engine")
    if engine_path.exists():
        raise FileExistsError("Engine already exists: {}".format(engine_path))
    if target.resolve() != args.model.resolve():
        if target.exists():
            raise FileExistsError("Model copy already exists: {}".format(target))
        shutil.copy2(str(args.model), str(target))
    model = YOLO(str(target))
    if model.task != "pose":
        raise ValueError("A pose model is required")
    exported = model.export(format="engine", device=0, imgsz=args.imgsz,
                            batch=1, dynamic=False, quantize=16,
                            simplify=False, opset=17, workspace=2)
    engine = YOLO(str(exported))
    if engine.task != "pose":
        raise RuntimeError("Exported engine did not preserve pose metadata")
    tracker = Path(__file__).resolve().parents[1] / "config/bytetrack_occlusion.yaml"
    result = engine.track(source=np.zeros((args.imgsz, args.imgsz, 3), dtype=np.uint8),
                          device=0, imgsz=args.imgsz, tracker=str(tracker),
                          persist=True, verbose=False)[0]
    if result.keypoints is None:
        raise RuntimeError("Exported engine did not return a pose result")
    print("Engine exported and pose/track smoke check passed:", exported)


if __name__ == "__main__":
    main()
