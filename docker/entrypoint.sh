#!/bin/bash
# ROS and the workspace, then the command (exec: it becomes PID 1 and gets docker stop's SIGTERM,
# so fastlio_manager can stop FAST-LIO cleanly).
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
# RECORD_MAP=true/false docker compose up -d: overrides record_map of config/manager.yaml.
# Not set: the yaml's value.
if [ -n "${RECORD_MAP}" ] && [[ "$1" == */fastlio_manager/manager ]]; then
    set -- "$@" -p "record_map:=${RECORD_MAP}"
fi
exec "$@"
