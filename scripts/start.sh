#!/usr/bin/env bash
set -e
# 可从任意工作目录调用；所有路径按本脚本所在的项目目录解析。
# config 只生成文件；navigation 默认 dry_run，只有 enable_motion:=true 才发实机速度。
G1_START_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_NAV_ROOT="$G1_START_ROOT"
export PYTHONPATH="$G1_START_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
g1_usage() {
  cat <<'USAGE'
用法：bash scripts/start.sh <命令> [参数]
  config       根据 config/hardware.yaml 生成运行配置
  web          启动导航网页；--simulation 连接 MuJoCo，--host 指定本机 Wi-Fi 地址
  build        编译项目；构建缓存位于 ~/.cache/g1_nav/workspaces/
  test         离线Python与C++检查；结果保存到 logs/development/
  mapping      启动建图；可加 rviz:=false
  save         导出地图；可加 --offline 或 --from-pcd
  navigation   启动导航；实机运动需加 enable_motion:=true
  simulation   MuJoCo仿真；scene:=normal 普通120㎡，scene:=complex 复杂384㎡
               首次运行 simulation setup；三维窗口加 gui:=true
               默认加载保存的共享仿真图；首次用 task:=mapping 建图，再 simulation save
               simulation assets 安装化学仪器模型；simulation scan 导出305实扫导航地图
               scene:=305 使用305实测布局；固定模板仅作 map_source:=scene 对照
  camera       PC2 相机：setup / start / stop / restart / status / logs
  wireless     无线操作PC2：configure / start / view / fetch
               记录存入 logs/wireless/
  report       重新生成最近一次导航评价报告；可传入某次测试目录
  points       地图标定点：teach / capture / set / list / go；仿真在子命令前加 --simulation
  arm-demo     按需测试上肢，可与导航并行：run <动作>、stop、status；run --help 查看动作名
               仿真在 run、stop 或 status 前加 --simulation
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
  build) exec bash "$G1_START_ROOT/scripts/build.sh" "$@" ;;
  test) exec bash "$G1_START_ROOT/scripts/test.sh" "$@" ;;
  config)
    exec /usr/bin/python3 -m g1_nav.configuration.generate_config "$@" ;;
  wireless)
    # configure/start/fetch need SSH and Python only; view also needs local ROS.
    if [[ "${1:-}" == view ]]; then
      source /opt/ros/humble/setup.bash
      g1_wireless_install="$(/usr/bin/python3 -m g1_nav.paths install)"
      if [[ -f "$g1_wireless_install/setup.bash" ]]; then source "$g1_wireless_install/setup.bash"; fi
      export PYTHONPATH="$G1_START_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
    fi
    cd "$G1_START_ROOT"
    exec /usr/bin/python3 -m g1_nav.wireless "$@" ;;
  save)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 -m g1_nav.mapping.export_map "$@" ;;
  points)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 -m g1_nav.stations.stations "$@" ;;
  arm-demo)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 -m g1_nav.arms.cli "$@" ;;
  web)
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
    # 网页先加载 ROS，按所选模式建立通信，随后可从页面启动导航。
    source /opt/ros/humble/setup.bash
    g1_web_install="$(/usr/bin/python3 -m g1_nav.paths install)"
    if [[ -f "$g1_web_install/setup.bash" ]]; then source "$g1_web_install/setup.bash"; fi
    export PYTHONPATH="$G1_START_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
    cd "$G1_START_ROOT"
    exec /usr/bin/python3 -m g1_nav.web.server "$@" ;;
  mapping|navigation)
    # 参数原样交给 ROS launch，例如 camera:=false、rviz:=false、evaluation:=false。
    source "$G1_START_ROOT/scripts/env.sh" navigation
    exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$G1_START_ROOT/src/g1_nav/bringup/$G1_START_MODE.launch.py" "$@" ;;
  simulation)
    source "$G1_START_ROOT/scripts/env.sh" navigation
    # 仿真中小矩阵计算频繁，避免 BLAS 线程抢占雷达、停车检查和渲染。
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
    # 与实机域 42 隔离，不启动雷达、PC2 或宇树 SDK；仅允许本机通信。
    export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
    # cgroup limits apply to the whole process tree, including the render
    # worker. Reserve at least 2 GiB of currently available RAM for the desktop.
    # A separate export is capped at 2 GiB, simulation at 5 GiB. OOM kills only
    # that scope; CPUQuota leaves cores available for the user's applications.
    g1_simulation_limited_exec() {
      local g1_sim_cap_mib="$1" g1_sim_cpu_quota="$2"
      shift 2
      local g1_sim_available_mib g1_sim_budget_mib g1_sim_cpu_list
      g1_sim_available_mib=$(/usr/bin/python3 -c 'from pathlib import Path; print(int(next(x.split()[1] for x in Path("/proc/meminfo").read_text().splitlines() if x.startswith("MemAvailable:")))//1024)')
      g1_sim_budget_mib=$((g1_sim_available_mib - 2048))
      ((g1_sim_budget_mib > g1_sim_cap_mib)) && g1_sim_budget_mib="$g1_sim_cap_mib"
      if ((g1_sim_budget_mib < 1536)); then
        echo '可用内存不足，未启动仿真/导出。请先关闭占内存的程序。' >&2
        exit 1
      fi
      if ! command -v systemd-run >/dev/null || ! systemctl --user show-environment >/dev/null 2>&1; then
        echo '无法启用仿真资源限制：需要可用的 systemd 用户会话。未启动仿真。' >&2
        exit 1
      fi
      # Some Ubuntu user slices do not delegate the CPU cgroup controller.
      # Affinity still enforces a limit in that case; prefer distinct cores.
      g1_sim_cpu_list=$(/usr/bin/python3 - "$((g1_sim_cpu_quota/100))" <<'PY'
import os, sys
from pathlib import Path
chosen, cores = [], set()
for cpu in sorted(os.sched_getaffinity(0)):
    base = Path('/sys/devices/system/cpu') / f'cpu{cpu}/topology'
    key = tuple((base/name).read_text().strip() for name in ('physical_package_id','core_id'))
    if key not in cores:
        chosen.append(cpu);cores.add(key)
    if len(chosen) >= int(sys.argv[1]): break
print(','.join(map(str, chosen)))
PY
      )
      echo "仿真资源上限：内存 ${g1_sim_budget_mib} MiB，CPU 集合 ${g1_sim_cpu_list}。"
      exec systemd-run --user --scope --quiet --collect \
        --unit="g1-nav-sim-${UID}-${BASHPID}" \
        --property="MemoryMax=${g1_sim_budget_mib}M" \
        --property="MemoryHigh=$((g1_sim_budget_mib*4/5))M" \
        --property="CPUQuota=${g1_sim_cpu_quota}%" \
        --property=CPUWeight=50 taskset --cpu-list "$g1_sim_cpu_list" "$@"
    }
    if [[ "${1:-}" == setup || "${1:-}" == assets || "${1:-}" == scan ]]; then
      g1_sim_setup_mode="$1"
      shift
      mkdir -p "$HOME/.cache/g1_nav/simulation"
      exec 9>"$HOME/.cache/g1_nav/simulation/instance.lock"
      flock -n 9 || { echo '请先退出仿真，再安装或更新仿真资源。' >&2; exit 1; }
      if [[ "$g1_sim_setup_mode" == assets ]]; then
        g1_simulation_limited_exec 2048 200 /usr/bin/python3 -m g1_nav.simulation.assets.lab_assets "$@"
      fi
      if [[ "$g1_sim_setup_mode" == scan ]]; then
        g1_simulation_limited_exec 4096 200 /usr/bin/python3 -m g1_nav.mapping.import_scan "$@"
      fi
      g1_simulation_limited_exec 2048 200 /usr/bin/python3 -m g1_nav.simulation.backends.locomotion "$@"
    fi
    if [[ "${1:-}" == route ]]; then
      shift
      exec /usr/bin/python3 -m g1_nav.simulation.tasks "$@"
    fi
    if [[ "${1:-}" == obstacle || "${1:-}" == drive || "${1:-}" == save ]]; then
      if [[ "$1" == save ]]; then
        g1_simulation_limited_exec 2048 200 /usr/bin/python3 -m g1_nav.simulation.bridge "$@"
      fi
      exec /usr/bin/python3 -m g1_nav.simulation.bridge "$@"
    fi
    # 同一用户只运行一套仿真，避免两组 Nav2 使用同一仿真通信域。
    mkdir -p "$HOME/.cache/g1_nav/simulation"
    exec 9>"$HOME/.cache/g1_nav/simulation/instance.lock"
    flock -n 9 || { echo '仿真已经运行，请先关闭上一套。' >&2; exit 1; }
    # MuJoCo physics, rendering, localization and Nav2 share up to six cores.
    g1_simulation_limited_exec 5120 600 /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$G1_START_ROOT/src/g1_nav/bringup/simulation.launch.py" "$@" ;;
  camera)
    # 独立相机入口：PC2 服务与导航分开管理，退出导航不等于停止 PC2 相机。
    source /opt/ros/humble/setup.bash
    exec /usr/bin/python3 -m g1_nav.camera.camera_control "$@" ;;
  report)
    exec /usr/bin/python3 -m g1_nav.evaluation.navigation_metrics --report "$@" ;;
  *) g1_usage; exit 2 ;;
esac
