#!/usr/bin/env bash
# All writable runtime state belongs to this checkout, including child processes.
set -euo pipefail
export PROJECT_ROOT
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export PROJECT_STATE="$PROJECT_ROOT/.runtime"
export TMPDIR="$PROJECT_STATE/tmp"
export TMP="$TMPDIR" TEMP="$TMPDIR"
export XDG_CACHE_HOME="$PROJECT_STATE/cache"
export XDG_CONFIG_HOME="$PROJECT_STATE/config"
export XDG_DATA_HOME="$PROJECT_STATE/data"
export XDG_STATE_HOME="$PROJECT_STATE/state"
export ROS_HOME="$PROJECT_STATE/ros"
export ROS_LOG_DIR="$PROJECT_STATE/logs/ros"
export ROS_TEST_RESULTS_DIR="$PROJECT_STATE/test-results"
export PIP_CACHE_DIR="$XDG_CACHE_HOME/pip"
export PIP_DISABLE_PIP_VERSION_CHECK=1 PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1 PYTHONUSERBASE="$PROJECT_STATE/python-user"
export PYTHONUNBUFFERED=1
export PYTHONPYCACHEPREFIX="$XDG_CACHE_HOME/python"
export YOLO_CONFIG_DIR="$XDG_CONFIG_HOME/ultralytics"
export YOLO_AUTOINSTALL=false YOLO_OFFLINE=true YOLO_VERBOSE=true
export MPLCONFIGDIR="$XDG_CACHE_HOME/matplotlib"
export TORCH_HOME="$XDG_CACHE_HOME/torch"
export TORCH_EXTENSIONS_DIR="$XDG_CACHE_HOME/torch-extensions"
export CUDA_CACHE_PATH="$XDG_CACHE_HOME/cuda"
export NUMBA_CACHE_DIR="$XDG_CACHE_HOME/numba"
export HF_HOME="$XDG_CACHE_HOME/huggingface"
export CCACHE_DIR="$XDG_CACHE_HOME/ccache"
export GIT_OPTIONAL_LOCKS=0
mkdir -p "$TMPDIR" "$ROS_HOME" "$ROS_LOG_DIR" "$ROS_TEST_RESULTS_DIR" \
    "$YOLO_CONFIG_DIR" "$MPLCONFIGDIR" "$CUDA_CACHE_PATH" "$TORCH_EXTENSIONS_DIR"
cd "$PROJECT_ROOT"

usage() {
    cat <<'EOF'
用法：
  ./project.sh build                 编译并准备项目内运行环境
  ./project.sh pose [参数:=值 ...]   启动挥手识别和 RealSense 相机
  ./project.sh voice [参数:=值 ...]  启动本地中文语音识别
  ./project.sh ros <命令> [参数 ...] 在项目 ROS 环境中运行命令
示例：
  ./project.sh ros rostopic echo /pose_stop
  ./project.sh voice microphone:=false
  ./project.sh pose start_camera:=false image_topic:=/camera/color/image_raw
EOF
}

command_name="${1:-help}"
if [[ "$command_name" == help || "$command_name" == --help || "$command_name" == -h ]]; then
    usage
    exit 0
fi
shift
case "$command_name" in build|pose|voice|ros) ;; *) usage >&2; exit 2 ;; esac
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo '缺少 ROS Noetic：/opt/ros/noetic/setup.bash' >&2
    exit 1
fi
set +u
source /opt/ros/noetic/setup.bash
set -u
if [[ "$command_name" == build ]]; then
    # GCC invokes its assembler/linker through PATH; prefer the matching system
    # tools over an unrelated Homebrew toolchain inherited from the desktop.
    export PATH="/usr/local/cuda/bin:/opt/ros/noetic/bin:/usr/bin:/bin:$PATH"
    bash "$PROJECT_ROOT/scripts/build_project.sh" "$@" 2>&1 | tee "$PROJECT_STATE/logs/build.log"
    exit "${PIPESTATUS[0]}"
fi
if [[ ! -f "$PROJECT_ROOT/yolo_ws/devel/setup.bash" ]]; then
    echo '请先运行 ./project.sh build' >&2
    exit 1
fi
set +u
source "$PROJECT_ROOT/yolo_ws/devel/setup.bash"
set -u
case "$command_name" in
    pose)
        pose_python="$PROJECT_ROOT/yolo_ws/.pose_runtime/venv/bin/python"
        [[ -x "$pose_python" ]] || { echo '视觉环境缺失，请先运行 ./project.sh build' >&2; exit 1; }
        # Conda's libffi.so.7 points at libffi 8; ROS cv_bridge needs the real
        # system libffi 7. Select it for this process without editing Conda.
        if [[ -f /usr/lib/aarch64-linux-gnu/libffi.so.7 ]]; then
            export LD_PRELOAD="/usr/lib/aarch64-linux-gnu/libffi.so.7${LD_PRELOAD:+:$LD_PRELOAD}"
        fi
        exec roslaunch yolo_pose_ros wave_stop.launch \
            "pose_python:=$pose_python" \
            "model:=$PROJECT_ROOT/yolo_ws/src/yolo_pose_ros/models/yolo26n-pose.pt" \
            start_camera:=true "$@"
        ;;
    voice)
        [[ -x "$PROJECT_ROOT/yolo_ws/.voice_runtime/venv/bin/python" ]] || {
            echo '语音环境缺失，请先运行 ./project.sh build' >&2; exit 1;
        }
        exec roslaunch voice_command_ros voice.launch "$@"
        ;;
    ros)
        [[ $# -gt 0 ]] || { usage >&2; exit 2; }
        exec "$@"
        ;;
esac
