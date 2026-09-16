# 请通过 start.sh 使用。只有当前终端及子进程采用这些 ROS 设置。
G1_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$G1_PROJECT_ROOT/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["ros_domain_id"])' "$G1_PROJECT_ROOT/config/hardware.yaml")"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
