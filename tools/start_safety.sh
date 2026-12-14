#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/sunrise/mechdog_ws/install/setup.bash
export ROS_DOMAIN_ID=42
exec ros2 run mechdog_navigation_ros safety_node --ros-args \
  -p use_simulated:=false \
  -p depth_source:=topic \
  -p depth_topic:=/mechdog/depth/image_raw \
  -p depth_info_topic:=/mechdog/depth/camera_info \
  -p ultrasonic_source:=none
