#!/usr/bin/env python3
"""Small, offline, CPU-only Cityscapes semantic worker for Jetson.

Use the existing yolo Python environment; optional dependencies live in this
project's .deps/semantic, not in the system or robotics environment:

  /home/paper/anaconda3/envs/yolo/bin/python semantic_worker.py \
      --input frame.jpg --output frame_semantics.npz

For repeated inference use --stdin (or --manifest requests.jsonl), one JSON
object per line: {"image_path": "frame.jpg", "output_path": "result.npz"}.
The model is loaded once. Each line produces a JSON status on stdout; errors
go to stderr as well. There are no ROS interactions or network downloads.

NPZ inputs must contain an HWC RGB array named rgb, image, or frame. Outputs
use input image resolution. ground_proxy includes road, sidewalk, and terrain;
it is a geometric support cue, not the final drivable-road label. removable
is the summed Cityscapes person/rider/vehicle probability (IDs 11 through 18).
Use --inference-width 1024 to resize the model input proportionally while
keeping output probabilities and labels at the original image resolution.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
from workspace_runtime import activate
activate()


ROOT = Path(__file__).resolve().parent
MODEL_REPOSITORY = "nvidia/segformer-b0-finetuned-cityscapes-1024-1024"
MODEL_REVISION = "21b3847fae21ddee674abd31129307b6a1235bd9"
WEIGHTS_SHA256 = "027ed78d8ff9c535df5a66361c92b9673cca3cb923cbeb8c5802385b6b93194c"
DEFAULT_MODEL_DIR = ROOT / ".models" / "segformer_b0_cityscapes"
DEFAULT_DEPS_DIR = ROOT / ".deps" / "semantic"


def configure_runtime(threads=2, deps_dir=DEFAULT_DEPS_DIR):
    """Apply limits before importing numerical libraries or torch."""
    threads = min(2, max(1, int(threads)))
    os.environ["CUDA_VISIBLE_DEVICES"] = ""
    os.environ["OMP_NUM_THREADS"] = str(threads)
    os.environ["MKL_NUM_THREADS"] = str(threads)
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["NUMEXPR_NUM_THREADS"] = "1"
    os.environ["TOKENIZERS_PARALLELISM"] = "false"
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"
    os.environ["HF_HOME"] = str(ROOT / ".cache" / "huggingface")
    os.environ["XDG_CACHE_HOME"] = str(ROOT / ".cache")
    if Path(deps_dir).is_dir():
        sys.path.insert(0, str(deps_dir))
    try:
        current_nice = os.getpriority(os.PRIO_PROCESS, 0)
        if current_nice < 19:
            os.nice(19 - current_nice)
    except (AttributeError, OSError):
        pass
    return threads


class SemanticWorker:
    def __init__(self, model_dir=DEFAULT_MODEL_DIR, threads=2,
                 deps_dir=DEFAULT_DEPS_DIR, max_inference_width=640,
                 inference_width=None):
        threads = configure_runtime(threads, deps_dir)
        import numpy as np
        import torch
        from PIL import Image
        from transformers import SegformerConfig, SegformerForSemanticSegmentation

        self.np, self.torch, self.Image = np, torch, Image
        self.max_inference_width = int(max_inference_width)
        if self.max_inference_width < 128:
            raise ValueError("max_inference_width must be at least 128")
        self.inference_width = None if inference_width is None else int(inference_width)
        if self.inference_width is not None and self.inference_width < 128:
            raise ValueError("inference_width must be at least 128")
        torch.set_num_threads(threads)
        torch.set_num_interop_threads(1)
        model_dir = Path(model_dir)
        weights = model_dir / "pytorch_model.bin"
        if not weights.is_file() or not (model_dir / "config.json").is_file():
            raise FileNotFoundError(
                "Local model is missing at %s; prepare the pinned model first. "
                "This worker intentionally performs no network access." % model_dir
            )
        h = hashlib.sha256()
        with weights.open("rb") as handle:
            for block in iter(lambda: handle.read(1024 * 1024), b""):
                h.update(block)
        if h.hexdigest() != WEIGHTS_SHA256:
            raise ValueError("Model weights do not match the pinned NVIDIA revision")
        config = SegformerConfig.from_json_file(str(model_dir / "config.json"))
        if config.num_labels != 19 or config.id2label.get(0) != "road":
            raise ValueError("Expected the 19-class Cityscapes segmentation model")
        self.model = SegformerForSemanticSegmentation(config).cpu().eval()
        # weights_only prevents loading arbitrary Python objects from the file.
        state = torch.load(str(weights), map_location="cpu", weights_only=True)
        self.model.load_state_dict(state, strict=True)
        del state
        self.mean = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)
        self.threads = threads

    def read_rgb(self, path):
        np, Image = self.np, self.Image
        path = Path(path)
        if path.suffix.lower() == ".npz":
            with np.load(str(path), allow_pickle=False) as arrays:
                key = next((k for k in ("rgb", "image", "frame") if k in arrays), None)
                if key is None:
                    raise ValueError("NPZ input requires rgb, image, or frame array")
                rgb = arrays[key]
            if rgb.ndim != 3 or rgb.shape[2] != 3:
                raise ValueError("NPZ input must be HWC RGB with exactly 3 channels")
            if rgb.dtype != np.uint8:
                if not np.issubdtype(rgb.dtype, np.floating):
                    raise ValueError("RGB must be uint8 or floating point in [0, 1]")
                if not np.isfinite(rgb).all() or rgb.min() < 0 or rgb.max() > 1:
                    raise ValueError("Floating point RGB must be finite and in [0, 1]")
                rgb = np.rint(rgb * 255.0).astype(np.uint8)
            return np.ascontiguousarray(rgb)
        with Image.open(str(path)) as image:
            return np.asarray(image.convert("RGB")).copy()

    def predict(self, rgb):
        np, torch, Image = self.np, self.torch, self.Image
        height, width = rgb.shape[:2]
        if height < 32 or width < 32:
            raise ValueError("Input image must be at least 32x32 pixels")
        inference_rgb = rgb
        target_width = self.inference_width if self.inference_width is not None else min(width, self.max_inference_width)
        if width != target_width:
            new_height = max(32, round(height * target_width / width))
            inference_rgb = np.asarray(Image.fromarray(rgb).resize(
                (target_width, new_height), Image.Resampling.BILINEAR
            )).copy()
        pixels = torch.from_numpy(inference_rgb).permute(2, 0, 1).unsqueeze(0)
        pixels = (pixels.to(dtype=torch.float32) / 255.0 - self.mean) / self.std
        with torch.inference_mode():
            logits = self.model(pixel_values=pixels).logits
            logits = torch.nn.functional.interpolate(
                logits, size=(height, width), mode="bilinear", align_corners=False
            )[0]
            probabilities = logits.softmax(dim=0)
            confidence, label = probabilities.max(dim=0)
            def probability(ids):
                value = probabilities[ids].sum(dim=0) if isinstance(ids, list) else probabilities[ids]
                return value.numpy().astype(np.float16)
            result = {
                "road": probability(0),
                "sidewalk": probability(1),
                "terrain": probability(9),
                "removable": probability(list(range(11, 19))),
                "ground_proxy": probability([0, 1, 9]),
                "label": label.numpy().astype(np.uint8),
                "confidence": confidence.numpy().astype(np.float16),
                "image_shape": np.asarray([height, width], dtype=np.int32),
                "inference_shape": np.asarray(inference_rgb.shape[:2], dtype=np.int32),
                "model_repository": np.asarray(MODEL_REPOSITORY),
                "model_revision": np.asarray(MODEL_REVISION),
            }
        return result

    def process(self, image_path, output_path):
        started = time.monotonic()
        image_path, output_path = Path(image_path), Path(output_path)
        if image_path.resolve() == output_path.resolve():
            raise ValueError("Input and output paths must differ")
        rgb = self.read_rgb(image_path)
        result = self.predict(rgb)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = output_path.with_name(output_path.name + ".%d.part" % os.getpid())
        try:
            with temporary.open("wb") as stream:
                self.np.savez_compressed(stream, **result)
            os.replace(str(temporary), str(output_path))
        finally:
            if temporary.exists():
                temporary.unlink()
        return {
            "ok": True, "image_path": str(image_path), "output_path": str(output_path),
            "shape": list(rgb.shape[:2]), "seconds": round(time.monotonic() - started, 3),
            "device": "cpu", "threads": self.threads,
        }


def emit(result):
    print(json.dumps(result, ensure_ascii=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--input", help="RGB JPEG/PNG or NPZ")
    mode.add_argument("--stdin", action="store_true", help="Read requests as JSONL from stdin")
    mode.add_argument("--manifest", help="Read requests from a JSONL file")
    mode.add_argument("--check-model", action="store_true", help="Validate and load model without inference")
    parser.add_argument("--output", help="Output NPZ, required with --input")
    parser.add_argument("--model-dir", default=str(DEFAULT_MODEL_DIR))
    parser.add_argument("--deps-dir", default=str(DEFAULT_DEPS_DIR))
    parser.add_argument("--threads", type=int, choices=(1, 2), default=2)
    parser.add_argument("--max-inference-width", type=int, default=640,
                        help="Downsampling width limit when --inference-width is omitted")
    parser.add_argument("--inference-width", type=int, default=None,
                        help="Resize model input to this width, preserving aspect ratio; overrides --max-inference-width")
    args = parser.parse_args(argv)
    if args.input and not args.output:
        parser.error("--input requires --output")
    started = time.monotonic()
    try:
        worker = SemanticWorker(args.model_dir, args.threads, args.deps_dir,
                                args.max_inference_width, args.inference_width)
    except Exception as error:
        emit({"ok": False, "phase": "model_load", "error": str(error)})
        return 1
    ready = {"ready": True, "device": "cpu", "threads": worker.threads,
             "inference_width": worker.inference_width,
             "model_revision": MODEL_REVISION, "load_seconds": round(time.monotonic() - started, 3)}
    if args.check_model:
        emit(ready)
        return 0
    print(json.dumps(ready), file=sys.stderr, flush=True)
    if args.input:
        try:
            emit(worker.process(args.input, args.output))
            return 0
        except Exception as error:
            emit({"ok": False, "image_path": args.input, "error": str(error)})
            return 1
    failures = 0
    stream = sys.stdin if args.stdin else open(args.manifest, "r", encoding="utf-8")
    try:
        for line_number, line in enumerate(stream, start=1):
            if not line.strip():
                continue
            request = None
            try:
                request = json.loads(line)
                if not isinstance(request, dict):
                    raise ValueError("Each request must be a JSON object")
                result = worker.process(request["image_path"], request["output_path"])
                if "id" in request:
                    result["id"] = request["id"]
                emit(result)
            except Exception as error:
                failures += 1
                result = {"ok": False, "line": line_number, "error": str(error)}
                if isinstance(request, dict) and "id" in request:
                    result["id"] = request["id"]
                emit(result)
                print("Request %d failed: %s" % (line_number, error), file=sys.stderr, flush=True)
    finally:
        if stream is not sys.stdin:
            stream.close()
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
