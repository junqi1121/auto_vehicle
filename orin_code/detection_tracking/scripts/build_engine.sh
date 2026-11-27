#!/usr/bin/env bash
# MANUAL GPU action: build a TensorRT engine; never called by build.sh/start.sh.
set -euo pipefail
DT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [ "${1:-}" = --help ]; then
  echo 'Run manually while the vehicle is parked and GPU load is acceptable.'
  echo 'Builds models/centerpoint_rpn.plan with the installed TensorRT 8.5.2.'
  echo 'Uses GPU tactic selection and up to 4096 MiB workspace; skips the inference benchmark.'
  exit 0
fi
if [ "$#" -ne 0 ]; then echo 'No arguments supported; see --help.' >&2; exit 2; fi
DT_ONNX="$DT_ROOT/vendor/Lidar_AI_Solution/CUDA-CenterPoint/model/rpn_centerhead_sim.onnx"
DT_ENGINE="$DT_ROOT/models/centerpoint_rpn.plan"
DT_TRTEXEC=/usr/src/tensorrt/bin/trtexec
if [ -e "$DT_ENGINE" ]; then
  echo "Engine already exists: $DT_ENGINE. Move it aside explicitly before rebuilding." >&2
  exit 1
fi
if [ ! -s "$DT_ONNX" ] || [ ! -x "$DT_TRTEXEC" ]; then
  echo 'Required bundled ONNX or installed trtexec is missing.' >&2
  exit 1
fi
mkdir -p "$DT_ROOT/models" "$DT_ROOT/logs"
DT_TEMP_ENGINE="$DT_ENGINE.tmp.$$"
DT_LOG="$DT_ROOT/logs/engine_build_$(date +%Y%m%d_%H%M%S).log"
trap 'rm -f -- "$DT_TEMP_ENGINE"' EXIT
echo "Manual GPU engine build starting. Log: $DT_LOG"
# TensorRT 8.5 uses --buildOnly; later versions call this --skipInference.
# Engine construction still uses GPU tactic timing even with this flag.
"$DT_ROOT/scripts/with_env.sh" nice -n 19 ionice -c 3 "$DT_TRTEXEC" \
  --onnx="$DT_ONNX" --saveEngine="$DT_TEMP_ENGINE" \
  --workspace=4096 --fp16 --inputIOFormats=fp16:chw --outputIOFormats=fp16:chw \
  --buildOnly 2>&1 | tee "$DT_LOG"
test -s "$DT_TEMP_ENGINE"
mv -n -- "$DT_TEMP_ENGINE" "$DT_ENGINE"
if [ -e "$DT_TEMP_ENGINE" ]; then echo 'Engine destination changed during build; refusing overwrite.' >&2; exit 1; fi
sha256sum "$DT_ENGINE" "$DT_ONNX" > "$DT_ROOT/models/engine.sha256"
dpkg-query -W -f='${Package}\t${Version}\n' libnvinfer8 cuda-toolkit-11-4 > "$DT_ROOT/models/engine_versions.txt"
echo "Engine prepared: $DT_ENGINE. No ROS nodes were launched."
