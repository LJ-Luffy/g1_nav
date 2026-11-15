#!/usr/bin/env bash
set -e
# Only builds local sources. Does not connect to or command the robot.
G1_BUILD_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_NAV_ROOT="$G1_BUILD_ROOT"
export PYTHONPATH="$G1_BUILD_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
source /opt/ros/humble/setup.bash
G1_BUILD_CACHE="$(/usr/bin/python3 -m g1_nav.paths workspace)"
mkdir -p "$G1_BUILD_ROOT/logs/development/colcon"
if [ ! -f "$G1_BUILD_ROOT/third_party/ros/livox_ros_driver2/package_ROS2.xml" ]; then
  echo '缺少源码子模块，请先运行 git submodule update --init --recursive' >&2
  exit 1
fi
G1_FAST_LIO_PATCH="$G1_BUILD_ROOT/third_party/patches/fast_lio_ros2_signal_handler.patch"
if ! git -C "$G1_BUILD_ROOT/third_party/ros/FAST_LIO_ROS2" apply --reverse --check \
    "$G1_FAST_LIO_PATCH" >/dev/null 2>&1; then
  git -C "$G1_BUILD_ROOT/third_party/ros/FAST_LIO_ROS2" apply "$G1_FAST_LIO_PATCH"
fi
cp "$G1_BUILD_ROOT/third_party/ros/livox_ros_driver2/package_ROS2.xml" \
   "$G1_BUILD_ROOT/third_party/ros/livox_ros_driver2/package.xml"
cd "$G1_BUILD_ROOT"
export MAKEFLAGS=-j1
exec colcon --log-base "$G1_BUILD_ROOT/logs/development/colcon" build \
  --base-paths "$G1_BUILD_ROOT/src" "$G1_BUILD_ROOT/third_party/ros" \
  --build-base "$G1_BUILD_CACHE/build" --install-base "$G1_BUILD_CACHE/install" \
  --executor sequential --parallel-workers 1 --symlink-install \
  "$@" \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
