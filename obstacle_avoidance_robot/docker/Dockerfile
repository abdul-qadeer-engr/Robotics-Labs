FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

# Install Gazebo Classic (Gazebo 11) + ROS 2 Gazebo integration and tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-rviz2 \
    ros-humble-image-transport-plugins \
    ros-humble-image-view \
    ros-humble-rqt-image-view \
    mesa-utils \
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# Workspace
WORKDIR /ros2_ws
COPY . /ros2_ws/src/my_robot

# Build the package
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    cd /ros2_ws && \
    colcon build --packages-select my_robot --symlink-install"

# Entrypoint
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENV GAZEBO_MODEL_PATH=/ros2_ws/install/my_robot/share:/opt/ros/humble/share
ENV QT_X11_NO_MITSHM=1

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "my_robot", "my_robot_gazebo.launch.py"]
