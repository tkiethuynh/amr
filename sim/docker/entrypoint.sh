#!/usr/bin/env bash
set -euo pipefail

# ROS setup scripts may reference unset variables under set -u
set +u
source /opt/ros/jazzy/setup.bash
if [ -f /ws/colcon/install/setup.bash ]; then
  source /ws/colcon/install/setup.bash
fi
set -u

exec "$@"
