# start.sh 自动加载；也可 source 到当前终端。设置仅影响当前终端及子进程。
G1_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_NAV_ROOT="$G1_PROJECT_ROOT"
export PYTHONPATH="$G1_PROJECT_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
source /opt/ros/humble/setup.bash
G1_INSTALL_PATH="$(/usr/bin/python3 -m g1_nav.paths install)" || return $?
if [ ! -f "$G1_INSTALL_PATH/setup.bash" ]; then
  echo '项目尚未编译，请先运行 bash scripts/start.sh build' >&2
  return 1
fi
source "$G1_INSTALL_PATH/setup.bash"
# Prefer this checkout after ROS prepends installed Python packages. Newly
# added Python modules remain usable before the next incremental build.
export PYTHONPATH="$G1_PROJECT_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
# 默认加载建图/导航通信；source scripts/env.sh camera 可独立查看原始相机话题。
G1_ROS_SETTINGS="$(/usr/bin/python3 -m g1_nav.configuration.common \
  --dds-environment "${1:-navigation}")" || return $?
mapfile -t G1_ROS_VALUES <<< "$G1_ROS_SETTINGS"
# 清除先前终端的其他 DDS XML，避免配置文件与所选中间件混用。
export ROS_DOMAIN_ID="${G1_ROS_VALUES[0]}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION="${G1_ROS_VALUES[1]}"
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
if [ -n "${G1_ROS_VALUES[2]:-}" ]; then
  export CYCLONEDDS_URI="${G1_ROS_VALUES[2]}"
fi
unset G1_ROS_SETTINGS G1_ROS_VALUES
