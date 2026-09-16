#!/usr/bin/env bash
# 明天真实建图后运行；需保留建图终端运行，保存后再 Ctrl+C 停止建图。
set -e
G1_SAVE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$G1_SAVE_ROOT/scripts/env.sh"
G1_SAVE_NAME="$(/usr/bin/python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["map_name"])' "$G1_SAVE_ROOT/config/hardware.yaml")"
G1_SAVE_DIR="$G1_SAVE_ROOT/maps/$G1_SAVE_NAME"
mkdir -p "$G1_SAVE_DIR"
/usr/bin/python3 /opt/ros/humble/bin/ros2 run nav2_map_server map_saver_cli \
  -t /rtabmap/map -f "$G1_SAVE_DIR/map" \
  --ros-args -p save_map_timeout:=15.0 -p map_subscribe_transient_local:=true
/usr/bin/python3 "$G1_SAVE_ROOT/scripts/save_cloud.py" --output "$G1_SAVE_DIR/map.pcd"
echo '地图导出完成。回到建图终端 Ctrl+C，让 RTAB-Map 正常保存并关闭数据库。'
