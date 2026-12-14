#!/usr/bin/env bash
# 起 quadruped 全栈前先停两个会和全栈打架的台架服务，退出后自动恢复：
#   rplidar.service        —— 与全栈自带的 rplidar 节点抢 /dev/ttyUSB0
#   lidar_bench_tf.service —— 台架 base_link→laser 静态 TF 会与 URDF 双发布
# ⚠ 本脚本未实机运行验证：起全栈会驱动底盘，必须人工在场。
# ⚠ safety_node 正在发 /unsafe/cmd_vel，师兄的 cmd_vel_safety_gate_node 会把它转发到底盘；
#    起全栈前先确认相机外参已标定（D13），否则是拿台架占位外参在开车。
set -e
systemctl --user stop rplidar.service lidar_bench_tf.service
trap 'systemctl --user start rplidar.service lidar_bench_tf.service' EXIT
source /opt/ros/humble/setup.bash
source /home/sunrise/quadruped_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch quadruped_bringup robot_full_stack.launch.py "$@"
