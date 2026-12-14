#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
source /home/chj/astra_ws/install/setup.bash
export ROS_DOMAIN_ID=42
exec ros2 launch astra_camera astra.launch.xml enable_color:=false enable_ir:=true
