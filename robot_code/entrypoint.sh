#!/bin/bash
set -e

# Nur Berechtigungen anpassen ohne Besitzerwechsel
ROSBAGS_DIR="${ROSBAGS_DIR:-/rosbags}"

if [ -d "$ROSBAGS_DIR" ]; then
    echo "Fixing permissions for rosbags directory: $ROSBAGS_DIR"
    chmod -R 755 "$ROSBAGS_DIR"
fi

# Source the main ROS 2 installation
source /opt/ros/humble/setup.bash

# Source our local workspace (if it has been built)
if [ -f "/root/ros2_ws/install/setup.bash" ]; then
  source /root/ros2_ws/install/setup.bash
fi

# Execute any command that was passed to the container
exec "$@"