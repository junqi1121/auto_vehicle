#!/usr/bin/env bash
set -euo pipefail
calibration_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ${PROJECT_ROOT:-} != "$calibration_root" ]]; then
    exec "$calibration_root/project.sh" ros /bin/bash "$calibration_root/calibrate_throttle.bash" "$@"
fi
echo 'RB throttle recording: stop 5_planning first; use normal joystick mode.'
exec roslaunch vehicle_throttle_calibration calibration.launch "$@"
