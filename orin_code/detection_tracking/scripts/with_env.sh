#!/usr/bin/env bash
# Execute one command in this project's environment, without changing the caller.
set -eo pipefail
DT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [ "$#" -eq 0 ]; then
  echo 'Usage: scripts/with_env.sh COMMAND [ARGUMENTS...]' >&2
  exit 2
fi
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV CONDA_PREFIX CONDA_DEFAULT_ENV
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH LD_PRELOAD
export PATH=/usr/local/cuda-11.4/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export LD_LIBRARY_PATH=/usr/local/cuda-11.4/lib64:/opt/ros/noetic/lib:/opt/ros/noetic/lib/aarch64-linux-gnu
export PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export ROS_HOME="$DT_ROOT/.ros"
export ROS_LOG_DIR="$DT_ROOT/logs/ros"
export ROS_TEST_RESULTS_DIR="$DT_ROOT/artifacts/test_results"
export TMPDIR="$DT_ROOT/tmp"
export PIP_CACHE_DIR="$DT_ROOT/.cache/pip"
export MPLBACKEND=Agg
export MPLCONFIGDIR="$DT_ROOT/.cache/matplotlib"
export XDG_CACHE_HOME="$DT_ROOT/.cache"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$TMPDIR" "$PIP_CACHE_DIR" "$MPLCONFIGDIR"
source /opt/ros/noetic/setup.bash
if [ -f "$DT_ROOT/ws/devel/setup.bash" ]; then
  source "$DT_ROOT/ws/devel/setup.bash"
fi
# Keep system/YOLO user-site packages out of the private tracker interpreter.
export PYTHONPATH="$DT_ROOT/ws/devel/lib/python3/dist-packages:/opt/ros/noetic/lib/python3/dist-packages"
exec "$@"
