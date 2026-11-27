#!/usr/bin/env bash
set -euo pipefail
: "${PROJECT_ROOT:?Run ./project.sh build}"
: "${PROJECT_STATE:?Run ./project.sh build}"
ws="$PROJECT_ROOT/yolo_ws"
voice="$ws/.voice_runtime"
pose="$ws/.pose_runtime"
base_python=/home/paper/anaconda3/envs/yolo/bin/python
jobs="${PROJECT_BUILD_JOBS:-6}"
mkdir -p "$PROJECT_STATE/downloads" "$PROJECT_STATE/wheels" "$pose"

echo '[1/5] 编译 Catkin 工作区'
(cd "$ws"; /opt/ros/noetic/bin/catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    -DCMAKE_BUILD_TYPE=Release -j"$jobs")

echo '[2/5] 修复项目内语音 Python 环境'
if ! "$voice/venv/bin/python" -c 'import sys; assert sys.base_prefix == "/usr"' >/dev/null 2>&1; then
    /usr/bin/python3 -m venv --copies --without-pip --system-site-packages "$voice/venv"
fi
"$voice/venv/bin/python" - <<'PY'
import numpy, sherpa_onnx, soundfile
print('语音依赖:', numpy.__version__, sherpa_onnx.__version__, soundfile.__version__)
PY

echo '[3/5] 准备项目内视觉环境（只读复用 Jetson PyTorch）'
if [[ ! -x "$base_python" ]]; then
    echo "缺少已有 Jetson Python：$base_python" >&2
    exit 1
fi
if [[ ! -x "$pose/venv/bin/python" ]]; then
    "$base_python" -m venv --without-pip --system-site-packages "$pose/venv"
fi
pose_python="$pose/venv/bin/python"
# These were previously supplied by the user's site-packages. Keep user-site
# disabled and provide the two dependencies inside the project instead.
if ! "$pose_python" -c 'import typing_extensions, packaging' >/dev/null 2>&1; then
    "$pose_python" -m pip install --ignore-installed --no-deps \
        typing_extensions==4.13.2 packaging==24.2
fi
if ! "$pose_python" - >/dev/null 2>&1 <<'PY'
from importlib.metadata import version
from pathlib import Path
import sys
for name, expected in [('ultralytics', '8.4.174'), ('ultralytics-thop', '2.2.2'),
                       ('lap', '0.5.12'), ('nvidia-ml-py', '12.560.30')]:
    if version(name) != expected:
        raise SystemExit(1)
import ultralytics
Path(ultralytics.__file__).resolve().relative_to(Path(sys.prefix).resolve())
PY
then
    "$pose_python" -m pip install --ignore-installed --no-deps --no-build-isolation \
        ultralytics==8.4.174 ultralytics-thop==2.2.2 lap==0.5.12 nvidia-ml-py==12.560.30
fi
if ! "$pose_python" - >/dev/null 2>&1 <<'PY'
import torchvision, sys
from pathlib import Path
assert torchvision.__version__.startswith('0.15.2')
assert str(Path(torchvision.__file__).resolve()).startswith(sys.prefix + '/')
assert torchvision.extension._has_ops()
PY
then
    archive="$PROJECT_STATE/downloads/torchvision-0.15.2.tar.gz"
    source_dir="$pose/torchvision-0.15.2"
    if [[ ! -f "$archive" ]]; then
        curl --fail --location --retry 3 \
            https://codeload.github.com/pytorch/vision/tar.gz/refs/tags/v0.15.2 \
            --output "$archive.part"
        mv "$archive.part" "$archive"
    fi
    if [[ ! -f "$source_dir/setup.py" ]]; then
        mkdir -p "$source_dir"
        tar -xzf "$archive" --strip-components=1 -C "$source_dir"
    fi
    wheel="$PROJECT_STATE/wheels/torchvision-0.15.2-cp38-cp38-linux_aarch64.whl"
    if [[ ! -f "$wheel" ]]; then
        (cd "$source_dir"
         export CUDA_HOME=/usr/local/cuda TORCH_CUDA_ARCH_LIST=8.7 FORCE_CUDA=1
         export MAX_JOBS="$jobs" BUILD_VERSION=0.15.2
         export TORCHVISION_USE_FFMPEG=0 TORCHVISION_USE_VIDEO_CODEC=0 TORCHVISION_USE_NVJPEG=0
         "$pose_python" -m pip wheel --no-deps --no-build-isolation \
             --wheel-dir "$PROJECT_STATE/wheels" .)
    fi
    "$pose_python" -m pip install --ignore-installed --no-deps "$wheel"
fi

echo '[4/5] 重新配置并编译本地 CUDA llama-server'
cmake_bin="$voice/venv/lib/python3.8/site-packages/cmake/data/bin/cmake"
llama="$voice/llama.cpp"
if [[ -f "$llama/build/CMakeCache.txt" ]] && \
    ! rg -Fq "CMAKE_HOME_DIRECTORY:INTERNAL=$llama" "$llama/build/CMakeCache.txt"; then
    mv "$llama/build" "$llama/build.pre-migration-$(date +%Y%m%d%H%M%S)"
fi
toolchain_args=()
if [[ ! -f "$llama/build/.project-system-toolchain-v1" ]]; then
    # Discard capability checks cached when GCC picked Homebrew's linker.
    toolchain_args=(-U 'OpenMP_*' -U 'GGML_MACHINE_SUPPORTS_*' -U 'GGML_COMPILER_SUPPORTS_*')
fi
"$cmake_bin" -S "$llama" -B "$llama/build" \
    "${toolchain_args[@]}" \
    -DCMAKE_BUILD_TYPE=Release -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 \
    -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
    -DCMAKE_BUILD_RPATH_USE_ORIGIN=ON -DGGML_CUDA_GRAPHS=OFF \
    -DLLAMA_CURL=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
    -DLLAMA_BUILD_SERVER=ON -DGGML_CCACHE=OFF
touch "$llama/build/.project-system-toolchain-v1"
"$cmake_bin" --build "$llama/build" --target llama-server --parallel "$jobs"

echo '[5/5] 检查可执行文件和 CUDA 算子'
"$voice/venv/bin/python" -c 'import rospy, rospkg, sherpa_onnx, soundfile'
"$pose_python" - <<'PY'
import torch, torchvision, ultralytics
print('torch:', torch.__version__, 'torchvision:', torchvision.__version__,
      'ultralytics:', ultralytics.__version__)
assert torch.cuda.is_available(), 'CUDA unavailable'
for device in ('cpu', 'cuda'):
    boxes = torch.tensor([[0.,0.,10.,10.], [1.,1.,9.,9.]], device=device)
    scores = torch.tensor([.9,.8], device=device)
    result = torchvision.ops.nms(boxes, scores, .5)
    assert result.cpu().tolist() == [0]
    print('NMS', device, 'OK')
PY
"$llama/build/bin/llama-server" --version
echo '构建完成。启动：./project.sh pose 或 ./project.sh voice'
