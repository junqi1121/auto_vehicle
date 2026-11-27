#!/usr/bin/env bash
# Record the existing ROS graph without starting vehicle nodes or a ROS master.
set -eo pipefail

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    cat <<'EOF'
Usage: ~/8_rosbag.bash [run_label]
Start the vehicle stack and cameras first, then run this script.
Records all topics except raw/compressed images, depth/disparity images and Theora video.
Point clouds, TF, camera calibration, controls, paths and detections are included.
Output: /home/paper/rosbags/<timestamp>_<label>_<unique>/
Optional output override: RECORD_ROOT=/another/folder ~/8_rosbag.bash [run_label]
Bags use LZ4 compression and split at 1024 MB; older parts are retained.
Press Ctrl+C once and allow rosbag to finish closing its current file.
EOF
    exit 0
fi

run_label="${1:-all_no_images}"
if (( $# > 1 )) || [[ ! $run_label =~ ^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$ ]]; then
    echo 'Use one optional label containing letters, digits, underscores, dots or hyphens.' >&2
    exit 2
fi
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo 'ROS Noetic is missing: /opt/ros/noetic/setup.bash' >&2
    exit 1
fi

record_root="${RECORD_ROOT:-/home/paper/rosbags}"
mkdir -p -- "$record_root"
record_root="$(cd -- "$record_root" && pwd -P)"
session_dir="$(mktemp -d "$record_root/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)_${run_label}_XXXXXX")"

# Keep this recorder's writable state beside its bags, independent of project.sh.
export ROS_HOME="$session_dir/runtime/ros"
export ROS_LOG_DIR="$session_dir/logs/ros"
export TMPDIR="$session_dir/runtime/tmp"
export TMP="$TMPDIR" TEMP="$TMPDIR"
export XDG_CACHE_HOME="$session_dir/runtime/cache"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$TMPDIR" "$XDG_CACHE_HOME"
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:$PATH"
set -u

echo "Recording folder: $session_dir"
# Use message types as well as topic names, so existing images with unusual
# names are excluded too. This only reads the master; it registers no node.
if ! timeout 10s /usr/bin/python3 - "$session_dir" <<'PY'
import json
from pathlib import Path
import re
import sys
from rosgraph import Master

folder = Path(sys.argv[1])
try:
    topics = sorted(Master('/rosbag_no_images_filter').getTopicTypes())
except Exception as exc:
    print('Cannot read ROS topics. Start the stack and check ROS_MASTER_URI: ' + str(exc), file=sys.stderr)
    sys.exit(1)

image_types = {
    'sensor_msgs/Image', 'sensor_msgs/CompressedImage',
    'stereo_msgs/DisparityImage', 'theora_image_transport/Packet',
}
excluded = [name for name, datatype in topics if datatype in image_types]
# Also filter conventional image/transport names announced after recording
# starts. Do not exclude a whole depth namespace: its PointCloud2, CameraInfo,
# metadata and image mouse-click topics should still be recorded.
generic = r'.*/([^/]*[Ii][Mm][Aa][Gg][Ee][^/]*|compressed(Depth)?|theora)(/(compressed(Depth)?|theora))?'
pattern = '^(' + '|'.join([re.escape(name) for name in excluded] + [generic]) + ')$'
(folder / 'exclude_regex.txt').write_text(pattern + '\n')
(folder / 'excluded_image_topics.txt').write_text(''.join(name + '\n' for name in excluded))
(folder / 'topic_types_start.json').write_text(json.dumps(dict(topics), indent=2) + '\n')
print('Excluding {} image/video topics found at startup, plus conventional image topic names.'.format(len(excluded)))
PY
then
    echo 'Recording was not started.' >&2
    exit 1
fi

IFS= read -r exclude_regex < "$session_dir/exclude_regex.txt"
cat > "$session_dir/README.txt" <<'EOF'
All ROS topics except raw/compressed RGB, depth/disparity images and Theora video.
LiDAR and camera-derived point clouds are retained, along with TF, odometry,
controls, paths, detections, camera calibration, metadata and parameter updates.
all_no_images_*.bag: LZ4-compressed recording, split at 1024 MB without deleting parts.
Latched messages such as /tf_static are repeated at each split.
excluded_image_topics.txt: image topics identified by message type at startup.
exclude_regex.txt: actual rosbag exclusion rule, also matching conventional image names.
topic_types_start.json: available topic names and types at startup.
Start cameras before this script so unusual image topic names can be identified
by type. A newly started image topic with an unconventional name requires
restarting the recorder to add its name to the exclusion list.
No node launches, parameter changes or vehicle commands are performed.
EOF

command=(rosbag record --all --exclude "$exclude_regex" --lz4
         --split --size 1024 --buffsize 256 --repeat-latched
         --output-prefix "$session_dir/all_no_images")
printf '%q ' "${command[@]}" > "$session_dir/record_command.txt"
printf '\n' >> "$session_dir/record_command.txt"
echo 'Recording all non-image topics. Point clouds are included.'
echo 'Press Ctrl+C to finish and close the bag files.'
exec "${command[@]}"
