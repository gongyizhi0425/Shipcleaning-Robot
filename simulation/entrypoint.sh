#!/bin/bash
set -e

# Source the main ROS 2 installation
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi

# Source our local workspace (if it has been built)
if [ -f /root/ros2_ws/install/setup.bash ]; then
  source /root/ros2_ws/install/setup.bash
fi

# Execute any command that was passed to the container
exec "$@"
