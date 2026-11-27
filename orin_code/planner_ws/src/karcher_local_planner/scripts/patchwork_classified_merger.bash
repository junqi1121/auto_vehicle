#!/usr/bin/env bash
# Keep the separately built segmentation workspace transparent to planning.
set -euo pipefail
workspace_dir="${PATCHWORK_WORKSPACE:-/home/paper/local_planner_ws}"
merger_binary="$workspace_dir/devel/lib/patchworkpp/classified_cloud_merger"
if [[ ! -x "$merger_binary" ]]; then
  echo "Missing classified-cloud merger: $merger_binary" >&2
  echo "Build it using $workspace_dir/build_patchwork.bash" >&2
  exit 1
fi
export ROS_LOG_DIR="$workspace_dir/log/ros"
export TMPDIR="$workspace_dir/tmp"
export XDG_CACHE_HOME="$workspace_dir/.cache"
export OMP_NUM_THREADS=1
exec "$merger_binary" "$@"
