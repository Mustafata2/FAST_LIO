#!/bin/bash
# ROS and the workspace, then the command (exec: it becomes PID 1 and gets docker stop's SIGTERM,
# so fastlio_manager can stop FAST-LIO cleanly).
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
