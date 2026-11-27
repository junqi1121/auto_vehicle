#!/usr/bin/env bash
# CPU compilation only. Does not create a TensorRT engine or launch any ROS node.
set -euo pipefail
DT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$DT_ROOT/ws"
exec "$DT_ROOT/scripts/with_env.sh" nice -n 19 ionice -c 3 \
  catkin_make -j1 -l1 \
  -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCATKIN_ENABLE_TESTING=OFF "$@"
