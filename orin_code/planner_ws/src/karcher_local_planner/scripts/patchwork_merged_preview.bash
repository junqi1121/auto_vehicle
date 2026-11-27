#!/usr/bin/env bash
# Bridge the separately built Patchwork++ binary without changing shell setup.
set -euo pipefail
workspace_dir="${PATCHWORK_WORKSPACE:-/home/paper/local_planner_ws}"
preview_binary="$workspace_dir/devel/lib/patchworkpp/sensor_preview"
if [[ ! -x "$preview_binary" ]]; then
  echo "Missing Patchwork++ preview binary: $preview_binary" >&2
  echo "Build it using $workspace_dir/build_patchwork.bash" >&2
  exit 1
fi
export ROS_LOG_DIR="$workspace_dir/log/ros"
export TMPDIR="$workspace_dir/tmp"
export XDG_CACHE_HOME="$workspace_dir/.cache"
export OMP_NUM_THREADS=1
exec "$preview_binary" "$@"
