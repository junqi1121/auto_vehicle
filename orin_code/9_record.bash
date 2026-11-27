#!/usr/bin/env bash
# Record the existing vehicle stack; this script never starts vehicle control.
set -eo pipefail

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "Usage: ~/7_record.bash [run_label]"
    echo "Start your normal vehicle stack first; press Ctrl+C to finish recording."
    echo "Default output: /home/paper/interaction/data/vehicle_runs/"
    echo "Optional: RECORD_ROOT=/another/folder ~/7_record.bash [run_label]"
    exit 0
fi
run_label="${1:-baseline}"
if (( $# > 1 )) || [[ ! $run_label =~ ^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$ ]]; then
    echo "Use one optional run label containing letters, digits, underscores, dots or hyphens." >&2
    exit 2
fi

record_root="${RECORD_ROOT:-/home/paper/interaction/data/vehicle_runs}"
mkdir -p -- "$record_root"
record_root="$(cd -- "$record_root" && pwd -P)"
session_dir="$(mktemp -d "$record_root/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)_${run_label}_XXXXXX")"

# Keep all recorder logs, caches and temporary files beside this recording.
export ROS_HOME="$session_dir/runtime/ros"
export ROS_LOG_DIR="$session_dir/logs/ros"
export TMPDIR="$session_dir/runtime/tmp"
export TMP="$TMPDIR" TEMP="$TMPDIR"
export XDG_CACHE_HOME="$session_dir/runtime/cache"
export XDG_CONFIG_HOME="$session_dir/runtime/config"
export XDG_DATA_HOME="$session_dir/runtime/data"
export XDG_STATE_HOME="$session_dir/runtime/state"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$TMPDIR" "$XDG_CACHE_HOME" \
    "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" "$XDG_STATE_HOME"

# Independent of project.sh; preserve the caller's ROS_MASTER_URI/IP/hostname.
source /opt/ros/noetic/setup.bash
source /home/paper/planner_ws/devel/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:$PATH"
set -u

echo "Starting vehicle performance recording..."
echo "Session: $session_dir"
if ! timeout 10s rosparam dump "$session_dir/parameters_start.yaml" \
        > "$session_dir/parameter_snapshot.log" 2>&1; then
    echo "Cannot read ROS parameters. Start the vehicle stack and check ROS_MASTER_URI." >&2
    cat "$session_dir/parameter_snapshot.log" >&2
    exit 1
fi

snapshot_graph() {
    local phase="$1"
    timeout 10s rostopic list -v > "$session_dir/topics_${phase}.txt" 2>&1 || true
    timeout 10s rosnode list > "$session_dir/nodes_${phase}.txt" 2>&1 || true
}
snapshot_graph start

# Preserve the implementation/configuration used for this baseline run.
mkdir "$session_dir/source_snapshot"
for source_file in \
    /home/paper/planner_ws/src/path_tracker/cfg/tracker.yaml \
    /home/paper/planner_ws/src/path_tracker/cfg/path_tracker.cfg \
    /home/paper/planner_ws/src/path_tracker/include/path_tracker/pid.hpp \
    /home/paper/planner_ws/src/path_tracker/include/path_tracker/speed_controller.hpp \
    /home/paper/planner_ws/src/path_tracker/cfg/throttle_map.yaml \
    /home/paper/planner_ws/src/path_tracker/include/path_tracker/path_tracker_node.hpp \
    /home/paper/planner_ws/src/path_tracker/src/path_tracker_node.cpp \
    /home/paper/planner_ws/src/hl_ctrl_mux/src/hl_ctrl_mux.cpp \
    /home/paper/planner_ws/src/ll_ctrl_mux/src/ll_ctrl_mux.cpp \
    /home/paper/auto_vehicle/src/vehicle_hardware_calibration/cfg/HardwareCalibration.cfg \
    /home/paper/auto_vehicle/src/vehicle_hardware_calibration/config/hardware_calibration.yaml \
    /home/paper/auto_vehicle/src/vehicle_hardware_calibration/scripts/steering_calibration_node.py; do
    if [[ -f $source_file ]]; then
        cp -- "$source_file" "$session_dir/source_snapshot/"
    fi
done
cp -- "${BASH_SOURCE[0]}" "$session_dir/source_snapshot/7_record.bash"

topics=(
    /vehicle/speed_kmh /vehicle/speed_mps
    /odom /Odometry /laser_odom /laser_odom_stamped /localization /map_to_odom
    /tf /tf_static /clock /imu /imu/data /livox/imu
    /path_tracker/current_speed /path_tracker/target_speed
    /path_tracker/pid_debug
    /path_tracker/planning/local_path /path_tracker/planning/global_path
    /path_tracker/planning/abs_position_error /path_tracker/planning/abs_heading_error
    /path_tracker/planning/abs_speed_error /path_tracker/planning/rms_position_error
    /path_tracker/planning/rms_heading_error /path_tracker/planning/rms_speed_error
    /cmd_vel_tracker /cmd_ll_ctrl_auto /cmd_ll_ctrl_raw /cmd_ll_ctrl
    /cmd_ll_ctrl_joy /joy /mode_state
    /speed_limit /collision_data /interaction/state /enter_station
    /voice/command /voice_stop /voice_go /pose_stop /rosout_agg
)
patterns=()
for topic in "${topics[@]}"; do
    patterns+=("^${topic}$")
done
# Include future dynamic-reconfigure updates, even from nodes started later.
patterns+=('^/.*/parameter_(updates|descriptions)$')
printf '%s\n' "${patterns[@]}" > "$session_dir/recorded_topic_patterns.txt"

cat > "$session_dir/README.txt" <<'EOF'
Vehicle baseline recording. No controller parameters are changed by this script.
parameters_start.yaml / parameters_end.yaml: ROS parameter server snapshots.
performance_*.bag: compressed ROS messages, split at 1024 MB without deleting old files.
*.bag.info.yaml: bag duration, message counts and recorded topic types.
topics_*.txt / nodes_*.txt: ROS graph at the start and end.
source_snapshot/: controller source/configuration and this recorder script.
recorder.log: recorder output, including buffer/disk warnings if any occur.
Only topics actually published during the run have messages in the bags.
CAN /vehicle/speed_kmh is in km/h; /vehicle/speed_mps and tracker speeds are in m/s.
CAN channels are recorded for comparison only; their reliability is not assumed.
Tracker target/current speed monitoring values are rounded to 0.1 m/s.
The controller uses /odom velocity; the direct CAN speed callback is currently inactive.
/path_tracker/pid_debug records the exact speed magnitude used by the PID, P/I/D contributions,
elapsed and integration dt, saturation, mode and overspeed flags, and the tracker throttle command.
cmd_vel_tracker, cmd_ll_ctrl_auto, cmd_ll_ctrl_raw and cmd_ll_ctrl contain control commands, not m/s.
cmd_ll_ctrl_raw is the nominal command; cmd_ll_ctrl is the hardware-trimmed serial input.
Bag timestamps are receive times; stamped messages retain their original header timestamps.
Raw images and point clouds are excluded to reduce recording load.
Use the odometry/pose/TF messages for localization and LiDAR odometry analysis.
EOF
{
    printf 'label=%s\nstarted=%s\n' "$run_label" "$(TZ=Asia/Shanghai date --iso-8601=seconds)"
    printf 'ROS_MASTER_URI=%s\nROS_IP=%s\nROS_HOSTNAME=%s\n' \
        "${ROS_MASTER_URI:-http://localhost:11311}" "${ROS_IP:-}" "${ROS_HOSTNAME:-}"
    printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-noetic}"
    df -h "$session_dir"
} > "$session_dir/session.txt"

record_pid=''
stop_requested=0
request_stop() {
    stop_requested=1
    if [[ -n $record_pid ]]; then
        kill -INT "$record_pid" 2>/dev/null || true
    fi
}
finish() {
    local result="$?"
    trap - EXIT
    if [[ -n $record_pid ]]; then
        kill -INT "$record_pid" 2>/dev/null || true
        wait "$record_pid" 2>/dev/null || true
    fi
    timeout 10s rosparam dump "$session_dir/parameters_end.yaml" \
        >> "$session_dir/parameter_snapshot.log" 2>&1 || true
    snapshot_graph end
    printf 'finished=%s\nexit_status=%s\n' \
        "$(TZ=Asia/Shanghai date --iso-8601=seconds)" "$result" >> "$session_dir/session.txt"
    local bag
    for bag in "$session_dir"/*.bag; do
        [[ -f $bag ]] || continue
        rosbag info --yaml "$bag" > "$bag.info.yaml" 2>> "$session_dir/recorder.log" || true
    done
    if (( result != 0 )); then
        echo "Recorder exited with status $result. Last log messages:" >&2
        tail -n 15 "$session_dir/recorder.log" >&2 || true
    fi
    echo "Recording saved: $session_dir"
}
trap request_stop INT TERM
trap finish EXIT

# Run the ROS recorder executable directly so Ctrl+C targets the actual recorder
# and lets it flush/index the bag before taking the final parameter snapshot.
/opt/ros/noetic/lib/rosbag/record --regex --lz4 --split --size=1024 \
    --repeat-latched --buffsize=128 --min-space=1G \
    -O "$session_dir/performance.bag" "${patterns[@]}" \
    > "$session_dir/recorder.log" 2>&1 &
record_pid=$!
echo "Recording speed, localization, odometry, inputs and live parameter updates."
echo "Press Ctrl+C once to finish and save the recording."

record_status=0
while true; do
    if wait "$record_pid"; then
        record_status=0
        break
    else
        record_status=$?
    fi
    # A signal can interrupt wait before the recorder has finished saving.
    kill -0 "$record_pid" 2>/dev/null || break
done
record_pid=''
if (( stop_requested && (record_status == 130 || record_status == 143) )); then
    record_status=0
fi
exit "$record_status"
