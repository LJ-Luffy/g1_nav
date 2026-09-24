# 脚本目录

| 入口 | 作用 |
| --- | --- |
| `start.sh check` | 离线检查，不连接 G1 行走接口 |
| `start.sh mapping` | MID360 + FAST-LIO2 + RTAB-Map 回环建图 |
| `save_map.sh` | 保存优化点云 `map.pcd` 和三维持久性过滤后的 `map.pgm/map.yaml`（需建图节点仍在运行） |
| `start.sh navigation` | MID360 + FAST-LIO2 + PCD GICP 定位 + Nav2，默认不发送实机速度 |
| `generate_config.py` | 从 `config/hardware.yaml` 生成算法与启动配置 |
| `save_occupancy_map.py` | 合并 `get_map` 射线栅格、优化关键帧、数据库三维占用/扫空证据与 PCD，保留静态家具 |
| `generate_static_map.py` | 只有 PCD 时的应急投影；不能可靠消除动态障碍 |

`launch_common.py` 负责共用传感器前端和模型显示。`odom_adapter.py` 负责 `odom → base_footprint → base_link` 及 `/odom`。`g1_cmd_bridge.py` 对 `vx/vy/wz` 限幅，并检查指令、里程计、原始点云和 GICP 定位的新鲜度。`navigation_metrics.py` 订阅 `/localization_pose` 记录导航表现。`save_cloud.py` 向 RTAB-Map 请求优化点云并写 PCD；它按 `rtabmap_msgs/srv/PublishMap` 类型发现服务，并保留 `/rtabmap/cloud_map` 中缓存的点云（`latch: true` 时，未变化的地图不会再次发布）。建图结束后重新运行 `start.sh mapping` 会从 `map.db` 恢复地图，之后再执行 `save_map.sh`。

`check_direct_lidar.sh` 只检查雷达直连；`query_mid360_destination.py` 查询雷达数据接收地址；`unitree_joint_state_bridge.py` 只读低状态以显示官方 G1 模型。运行前通过 `env.sh` 加载 ROS 环境、工作空间和 ROS Domain ID。

`check_time_sync.py` 在前端运行时只读采集 MID360 点云、IMU 和 FAST-LIO 里程计时间戳，显示相对本机接收时刻的差值，并尝试读取 chrony/NTP 状态。

构建新 C++ 节点时用单任务控制内存：

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j1 colcon build --packages-select g1_navigation --executor sequential --parallel-workers 1 --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
```
