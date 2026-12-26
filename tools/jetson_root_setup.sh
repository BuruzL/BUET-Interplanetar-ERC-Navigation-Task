#!/bin/bash
# One-time root setup for this workspace on the Jetson (Ubuntu 24.04 + ROS 2 Jazzy).
# Run with:  sudo bash <workspace>/tools/jetson_root_setup.sh
set -e
USER_HOME=$(getent passwd "${SUDO_USER:-$USER}" | cut -d: -f6)

echo "== apt packages =="
apt-get update
apt-get install -y \
  build-essential cmake git wget can-utils \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  libceres-dev libgtsam-dev libopencv-dev libapr1-dev libpcl-dev \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-nav2-msgs ros-jazzy-nav2-core ros-jazzy-nav2-behaviors ros-jazzy-nav2-behavior-tree \
  ros-jazzy-nav2-util ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-common ros-jazzy-behaviortree-cpp \
  ros-jazzy-pcl-ros ros-jazzy-grid-map-ros ros-jazzy-grid-map-core ros-jazzy-grid-map-msgs \
  ros-jazzy-grid-map-visualization \
  ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-controller-interface ros-jazzy-hardware-interface ros-jazzy-realtime-tools \
  ros-jazzy-controller-manager ros-jazzy-controller-manager-msgs \
  ros-jazzy-position-controllers ros-jazzy-joint-state-broadcaster \
  ros-jazzy-twist-mux ros-jazzy-robot-localization \
  ros-jazzy-apriltag-ros ros-jazzy-apriltag-msgs \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-teleop-twist-joy ros-jazzy-joy

echo "== rosdep init =="
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init

echo "== Livox SDK2 install (already built in ~/Livox-SDK2/build) =="
make -C "$USER_HOME/Livox-SDK2/build" install
ldconfig

echo "== allow ip to raise the CAN link without root =="
setcap cap_net_admin+ep "$(readlink -f "$(which ip)")"

echo "DONE - root setup complete"
