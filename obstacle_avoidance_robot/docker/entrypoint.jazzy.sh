#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
  source /ros2_ws/install/setup.bash
fi

export GZ_SIM_RESOURCE_PATH=/ros2_ws/install/my_robot/share:/ros2_ws/src/my_robot:${GZ_SIM_RESOURCE_PATH:-}
export IGN_GAZEBO_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH}:${IGN_GAZEBO_RESOURCE_PATH:-}

exec "$@"
