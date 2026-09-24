#!/usr/bin/env bash
set -euo pipefail

# Run on the G1's onboard Ubuntu computer after copying this project there.
G1_CAMERA_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["ros_domain_id"])' "$G1_CAMERA_ROOT/config/hardware.yaml")"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0

/usr/bin/python3 -c 'import cv2, rclpy' || {
  echo '机器人端缺少 python3-opencv 或 ROS 2 rclpy。' >&2
  exit 1
}
ros2 pkg prefix realsense2_camera >/dev/null || {
  echo '机器人端缺少 realsense2_camera；D455 驱动必须安装在接入相机 USB 的电脑上。' >&2
  exit 1
}
exec ros2 launch "$G1_CAMERA_ROOT/launch/head_camera_onboard.launch.py" "$@"
