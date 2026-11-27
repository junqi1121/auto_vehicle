#!/usr/bin/env bash
echo "Starting voice, pose and interaction..."
echo "Da Junqi+Wuqiang PP"
# project.sh sources the interaction workspace and keeps logs/caches in the project.
exec /home/paper/interaction/project.sh ros roslaunch /home/paper/launch/6_interaction.launch "$@"
