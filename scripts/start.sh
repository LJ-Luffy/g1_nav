#!/usr/bin/env bash
set -e
G1_START_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [ "$#" -lt 1 ]; then
  echo '用法：bash scripts/start.sh check | mapping | navigation [rviz:=false]'
  exit 2
fi
G1_START_MODE="$1"
shift
source "$G1_START_ROOT/scripts/env.sh"
case "$G1_START_MODE" in
  check) exec /usr/bin/python3 "$G1_START_ROOT/scripts/check_offline.py" "$@" ;;
  mapping|navigation)
    exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$G1_START_ROOT/launch/$G1_START_MODE.launch.py" "$@" ;;
  *) echo '只支持 check、mapping、navigation'; exit 2 ;;
esac
