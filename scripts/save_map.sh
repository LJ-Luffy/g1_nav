#!/usr/bin/env bash
# 建图后运行；RTAB-Map 仍需在运行，以导出位姿图优化后的 PCD。
set -e
G1_SAVE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$G1_SAVE_ROOT/scripts/env.sh"
G1_SAVE_NAME="$(/usr/bin/python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["map_name"])' "$G1_SAVE_ROOT/config/hardware.yaml")"
G1_SAVE_DIR="$G1_SAVE_ROOT/maps/$G1_SAVE_NAME"
mkdir -p "$G1_SAVE_DIR"
/usr/bin/python3 "$G1_SAVE_ROOT/scripts/save_cloud.py" --output "$G1_SAVE_DIR/map.pcd"
/usr/bin/python3 "$G1_SAVE_ROOT/scripts/save_occupancy_map.py" --output-dir "$G1_SAVE_DIR"
echo '优化后三维 PCD 与多帧静态障碍二维图均已导出。回到建图终端 Ctrl+C，让 RTAB-Map 正常关闭数据库。'
