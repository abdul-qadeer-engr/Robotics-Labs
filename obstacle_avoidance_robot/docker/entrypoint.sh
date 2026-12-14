#!/usr/bin/env bash
set -e

# Source ROS 2
source /opt/ros/humble/setup.bash

# Source workspace if built
if [ -f /ros2_ws/install/setup.bash ]; then
  source /ros2_ws/install/setup.bash
fi

# Gazebo Classic environment (helps with model/resource resolution)
export GAZEBO_RESOURCE_PATH=${GAZEBO_RESOURCE_PATH:-/usr/share/gazebo-11}
export GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH:-/ros2_ws/install/my_robot/share}

exec "$@"
