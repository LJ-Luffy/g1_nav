#!/usr/bin/env bash
set -e
G1_START_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
g1_usage() {
  cat <<'USAGE'
用法：bash scripts/start.sh <命令> [参数]
  config       根据 config/hardware.yaml 生成运行配置
  mapping      启动建图；可加 rviz:=false
  save         导出地图；可加 --offline 或 --from-pcd
  navigation   启动导航；实机运动需加 enable_motion:=true
  camera       PC2 相机：setup / start / stop / restart / status / logs
  report       重新生成最近一次导航评价报告；可传入某次测试目录
USAGE
}
if [ "$#" -lt 1 ]; then
  g1_usage
  exit 2
fi
G1_START_MODE="$1"
shift
case "$G1_START_MODE" in
  -h|--help) g1_usage ;;
  config)
    exec /usr/bin/python3 "$G1_START_ROOT/scripts/internal/generate_config.py" "$@" ;;
  save)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 "$G1_START_ROOT/scripts/internal/export_map.py" "$@" ;;
  mapping|navigation)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$G1_START_ROOT/launch/$G1_START_MODE.launch.py" "$@" ;;
  camera)
    source /opt/ros/humble/setup.bash
    exec /usr/bin/python3 "$G1_START_ROOT/scripts/internal/camera_control.py" "$@" ;;
  report)
    exec /usr/bin/python3 "$G1_START_ROOT/scripts/internal/navigation_metrics.py" --report "$@" ;;
  *) g1_usage; exit 2 ;;
esac
