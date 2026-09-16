#!/usr/bin/env bash
# Sensor-only check. Query the actual destination while the Livox driver runs.
G1_CHECK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$G1_CHECK_ROOT/scripts/env.sh"
set -e

G1_CHECK_LOG_DIR="$G1_CHECK_ROOT/ros2_ws/log/direct_lidar_check"
mkdir -p "$G1_CHECK_LOG_DIR"
export ROS_LOG_DIR="$G1_CHECK_LOG_DIR"
G1_CHECK_DRIVER_LOG="$G1_CHECK_LOG_DIR/driver.log"
G1_CHECK_DRIVER="$G1_CHECK_ROOT/ros2_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
G1_CHECK_QUERY="$(dirname "${BASH_SOURCE[0]}")/query_mid360_destination.py"

if [ ! -x "$G1_CHECK_DRIVER" ]; then
  echo "找不到本机 Livox 驱动：$G1_CHECK_DRIVER"
  exit 1
fi

echo '启动本机 MID-360 驱动，尝试让雷达直发电脑；不发送 G1 行走指令。'
stdbuf -oL -eL "$G1_CHECK_DRIVER" --ros-args \
  -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 \
  -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame \
  -p user_config_path:="$G1_CHECK_ROOT/config/MID360_config.json" \
  -p cmdline_input_bd_code:=livox0000000001 \
  >"$G1_CHECK_DRIVER_LOG" 2>&1 &
G1_CHECK_DRIVER_PID=$!

g1_check_cleanup() {
  trap - EXIT
  if kill -0 "$G1_CHECK_DRIVER_PID" 2>/dev/null; then
    kill -INT "$G1_CHECK_DRIVER_PID" 2>/dev/null || true
    for G1_CHECK_WAIT in 1 2 3 4 5 6 7 8 9 10; do
      if ! kill -0 "$G1_CHECK_DRIVER_PID" 2>/dev/null; then break; fi
      sleep 0.2
    done
    if kill -0 "$G1_CHECK_DRIVER_PID" 2>/dev/null; then
      kill -TERM "$G1_CHECK_DRIVER_PID" 2>/dev/null || true
      for G1_CHECK_WAIT in 1 2 3 4 5 6 7 8 9 10; do
        if ! kill -0 "$G1_CHECK_DRIVER_PID" 2>/dev/null; then break; fi
        sleep 0.2
      done
    fi
    if kill -0 "$G1_CHECK_DRIVER_PID" 2>/dev/null; then
      echo '本机 Livox 测试驱动未正常退出，强制结束该测试进程。'
      kill -KILL "$G1_CHECK_DRIVER_PID" 2>/dev/null || true
    fi
  fi
  wait "$G1_CHECK_DRIVER_PID" 2>/dev/null || true
}
trap g1_check_cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

sleep 3
echo '驱动运行中，查询雷达当前的实际发送地址（只读）...'
python3 "$G1_CHECK_QUERY" || true
echo '等待一帧点云（最多 25 秒）...'
if ! timeout 25 ros2 topic echo --no-daemon --once --field point_num \
  /livox/lidar livox_ros_driver2/msg/CustomMsg; then
  echo '25 秒内没有收到本机 Livox 点云。驱动日志末尾：'
  tail -n 30 "$G1_CHECK_DRIVER_LOG"
  echo '再次查询雷达当前的实际发送地址（驱动仍在运行）...'
  python3 "$G1_CHECK_QUERY" || true
  exit 1
fi

echo '等待一帧 IMU（最多 15 秒）...'
if ! timeout 15 ros2 topic echo --no-daemon --once --field header \
  /livox/imu sensor_msgs/msg/Imu; then
  echo '点云已收到，但没有收到 IMU。驱动日志末尾：'
  tail -n 30 "$G1_CHECK_DRIVER_LOG"
  exit 1
fi

echo '通过：电脑上的 Livox 驱动已收到 MID-360 点云和 IMU。'
