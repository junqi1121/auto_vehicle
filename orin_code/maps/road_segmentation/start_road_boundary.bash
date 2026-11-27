#!/usr/bin/env bash
# All new resources stay in this workspace. No build, install, or shell config edit.
set -e
BOUNDARY_TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BOUNDARY_MODE="${1:-preview}"
case "$BOUNDARY_MODE" in
  preview) BOUNDARY_LAUNCH=road_boundary_overlay.launch ;;
  planning) BOUNDARY_LAUNCH=planning_with_road_boundary.launch ;;
  *) echo "Usage: $0 {preview|planning} [roslaunch argument:=value ...]" >&2; exit 2 ;;
esac
if [ "$#" -gt 0 ]; then shift; fi
export PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$BOUNDARY_TASK_ROOT/.cache/ros"
export ROS_LOG_DIR="$BOUNDARY_TASK_ROOT/.cache/ros/log"
export TMPDIR="$BOUNDARY_TASK_ROOT/.cache/tmp"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$TMPDIR"
source /home/paper/planner_ws/devel/setup.bash
export ROS_PACKAGE_PATH="$BOUNDARY_TASK_ROOT/ros_packages${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
cd -- "$BOUNDARY_TASK_ROOT"
exec roslaunch "$BOUNDARY_TASK_ROOT/$BOUNDARY_LAUNCH" "$@"
