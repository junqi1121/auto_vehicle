#!/usr/bin/env bash
echo "Starting detection and tracking..."
# start.sh sources the private workspace and checks the engine/master/publishers.
(
    exec /home/paper/detection_tracking/scripts/start.sh \
        --launch-file /home/paper/launch/7_detection_tracking.launch "$@"
)
