# G1 MID360 三维建图、PCD 定位与 Nav2 导航

适用环境：Ubuntu 22.04、ROS 2 Humble、G1 原装 Livox MID360S。实机雷达、安装外参、机器人轮廓和速度限制来自 `config/hardware.yaml`。

## 运行链路

```text
MID360 CustomMsg + IMU ── FAST-LIO2 ── /Odometry ── odom_adapter ── odom → base_footprint
                         │                  └── /odom
                         └── /cloud_registered_body
                                  ├── 建图：RTAB-Map ICP 回环 + 位姿图优化 → map.pcd
                                  └── 导航：PCD GICP 定位 → map → odom
RTAB-Map 射线栅格 + 多帧三维障碍/扫空证据 ── map.pgm + map.yaml ── map_server ── SmacPlanner2D
MID360 CustomMsg ── 独立 PointCloud2(/livox/points) ── odom 局部 costmap ── MPPI Omni
Nav2 /cmd_vel ── G1 SetVelocity(vx, vy, wz)
```

FAST-LIO2 仅提供高频局部连续运动。长期地图定位由 `gicp_localizer` 完成，按点云消息时间查 TF，再把匹配后的 `map → odom` 以当前时间持续发布供 Nav2 使用。建图时 RTAB-Map 使用 ICP 约束、回环检测与位姿图优化；导航时不运行 RTAB-Map 定位。

原始 MID360 点云单独转换为 `/livox/points`。Nav2 在 `odom` 坐标系中按碰撞高度过滤并投影到局部二维代价地图，再按 G1 footprint 和 clearance 膨胀。静态图尽量保留反复观测到的桌椅，并排除被后续扫空的人和临时障碍；全局代价地图只加载静态图。

## 一次性构建与配置

```bash
cd ~/g1_slam_nav/ros2_ws
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j1 colcon build --executor sequential --parallel-workers 1 --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ..
/usr/bin/python3 scripts/generate_config.py
bash scripts/start.sh check
```

单任务构建适合这台 16 GiB 内存电脑。定位采用 PCL GICP，不依赖 NDT_OMP；GICP 默认约 1 Hz，并对地图、扫描降采样及局部裁剪。后续调整 `config/hardware.yaml` 后，重新运行 `scripts/generate_config.py`。

## 建图和导出

确认网卡 `enp0s31f6` 持有 `192.168.123.222`，且 MID360S 位于 `192.168.123.120`。可先运行 `bash scripts/check_direct_lidar.sh` 检查点云与 IMU；它不控制 G1 行走。

```bash
bash scripts/start.sh mapping rviz:=true
# 完成一轮覆盖、确认回环后，在另一终端执行：
bash scripts/save_map.sh
```

`save_map.sh` 请求 RTAB-Map 发布优化后的三维点云并保存 `maps/room_01/map.pcd`。二维图先读取 `get_map` 的射线栅格，再结合 `get_map_data2` 的优化关键帧位姿、`map.db` 中每帧的三维障碍/扫空栅格与 `map.pcd`，把多帧稳定观测到的桌椅恢复为占用，尽量避免把移动的人影固化。**这一步要求建图节点仍在运行。** 服务名带节点名前缀，脚本按类型自动发现。`latch: true` 时，未变化的地图不会重复发布点云，因此 `save_cloud.py` 也会接收已缓存的非空地图点云。导出完成后再正常结束建图进程以关闭 `map.db`。

如果建图已经结束，重新运行 `bash scripts/start.sh mapping` 会从 `maps/room_01/map.db` 恢复地图（机器人不必移动），然后重新执行 `bash scripts/save_map.sh` 即可。结束建图时请只按一次 Ctrl+C 并等待终端出现 `Saving database/long-term memory...done!`，中途被强杀会让 `map.db` 不完整。RTAB-Map 退出时要把地图写回数据库，而 `ros2 launch` 默认只给 5 秒（`sigterm_timeout`/`sigkill_timeout`）就会升级成 SIGTERM/SIGKILL，地图较大时容易在写入中途被杀，建议建图时加大等待：

```bash
bash scripts/start.sh mapping sigterm_timeout:=60
```

只有 PCD、没有运行中的 RTAB-Map 时，可用旧的纯点云投影**应急**生成二维图：

```bash
/usr/bin/python3 scripts/generate_static_map.py
```

`rtabmap-export` 可单独检查数据库中的原始射线栅格，但不会应用本项目的桌椅恢复过滤。为避免破坏数据库，先复制再导出：

```bash
mkdir -p /tmp/export
cp maps/room_01/map.db /tmp/export/map.db
source /opt/ros/humble/setup.bash
rtabmap-export --map --opt 2 --output map --output_dir /tmp/export /tmp/export/map.db
```

默认二维图不是把 PCD 中每个点直接标为永久障碍，也不是只保存会扫掉桌面的二维射线栅格。脚本按 `static_map.persistence_voxel_size` 划分三维体素，每帧只计一次观测；达到 `min_keyframe_observations` 且占用帧占“占用+同高度扫空”帧的比例不低于 `min_occupancy_ratio`，才把 PCD 中对应点投影回二维图。默认分别为 0.20 m、4 帧和 0.20。调整阈值后重新运行 `bash scripts/save_map.sh`；提高阈值能更积极去人影，但也可能损失细桌腿。本机数据库的纯射线栅格占用约 2,400 格，恢复后的测试结果约 8,100 格（均为 5 cm 栅格）。PGM 中灰度 205 表示未知，`free_thresh: 0.196` 保证 Nav2 不把它误读为空闲。地图不预先膨胀，G1 footprint 与 clearance 由 Nav2 的 inflation layer 在规划时处理。

参考项目的 [PCD 转 2D 工具](https://github.com/koide3/pointcloud_to_2dmap/blob/master/src/pointcloud_to_2dmap.cpp)按像素点数阈值生成地图，还提供[手工地图编辑器](https://github.com/trcp/g1_ws/blob/main/src/mapeditor.py)。但密集的人体点云同样可能超过阈值；本项目结合三维重复观测与同高度扫空证据。**若人始终挡住同一处、没有后续空闲观测，单靠已有记录无法可靠判断其身后是墙还是空地**；应让人离开后补扫，或检查并人工修图。`map.pcd` 仍含可能的动态点，未对三维定位地图做自动删人。投入实机导航前务必在 RViz 核对二维图的墙、桌腿和狭窄通道。

## RViz 建图与导航画面

`config/mapping.rviz` 和 `config/navigation.rviz` 参照 [trcp/g1_ws 的 G1 RViz 布局](https://github.com/trcp/g1_ws/blob/56946b4168cfc4bf5309b38bcd6aa1c319de986c/src/g1_description/rviz/g1.rviz)及[导航画面](https://github.com/trcp/g1_ws/blob/56946b4168cfc4bf5309b38bcd6aa1c319de986c/src/g1.rviz)，并接入本项目实际发布的话题。两个窗口都以 `map` 为固定坐标系，默认跟随 `base_footprint`，显示 G1 模型、MID360 点云和关键 TF。

建图画面叠加 `/rtabmap/map`、实时配准点云和 FAST-LIO `/path` 轨迹。完成导出后，可在 Displays 中开启 `Optimized 3D cloud after export` 查看 `/rtabmap/cloud_map`；该图层默认关闭，以免持续绘制全局点云。建图时也可使用 `enable_joint_feedback:=false` 显示零位静态模型。

导航主画面使用可用鼠标旋转、缩放的 3D 跟随视角，叠加 `/map` 静态图、半透明局部/全局 costmap、G1 footprint、`/plan` 全局路径和 `/goal_pose` 目标。MPPI 的 `/trajectories` 采样轨迹与 `/transformed_global_plan` 局部跟踪路径对应参考项目的 DWA 轨迹显示；可视化每 20 条候选轨迹取 1 条、每 5 个轨迹点取 1 个，以控制电脑负载。使用工具栏的 **2D Pose Estimate** 设置重定位初值，使用 **2D Goal Pose** 下发 Nav2 目标。costmap 透明度只影响 RViz 显示，不改变导航膨胀半径或 `map.pgm` 内容。

左侧 `D455_HeadCamera` 使用 RViz Camera 图层，订阅 `/head_camera/d455/color/image_raw`，并在 RGB 图像上叠加可见的 MID360 点云、MPPI Marker、路径、目标与 TF。相机画面需要同名的 `/head_camera/d455/color/camera_info`，叠加投影还需要相机光学坐标系连到 `map` 的 TF。若机器人端已经发布这些话题，直接启动导航即可订阅。本机 USB 接入 D455 时可在安装 `realsense2_camera` 后使用 `enable_d455_camera:=true` 启动 640×480、15 Hz 的 RGB 发布节点。

`config/d455_mount.yaml` 保存了参考项目中 D455 中立位置到本项目 `head_link` 的估算外参。实测安装位姿后，使用 `enable_d455_mount_tf:=true` 才会发布该静态 TF；若机器人端已提供 `d455_link` 的父 TF，则保持关闭以免重复发布。相机转动时需要来自实际云台的动态 TF，否则 3D 叠加只能代表中立位置。参考项目的 `/human_pose_markers`、`/nu_ros2/detect_poses` 和 `/nu_ros2/poses` 检测图层也已配置为启用；对应检测节点开始发布后，标记会出现在 3D 主画面和相机叠加画面中。

## 定位、导航与重定位

```bash
bash scripts/start.sh navigation rviz:=true
```

导航要求同一地图目录中有 `map.pcd`、`map.pgm` 和 `map.yaml`。GICP 默认用 `map → odom` 单位变换作初始猜测；重启后若机器人不在原建图起点附近，应在 RViz 的 **2D Pose Estimate** 发布 `/initialpose`。初始位姿只是匹配种子，只有 GICP 收敛且残差合格，才发布 `/localization_pose` 和 `map → odom`。定位失效时，命令桥停止输出有效运动指令。房间几何重复时要核对重定位是否落在正确位置。

MPPI 设置 `motion_model=Omni`，使用 `vx / vy / wz`。默认 `enable_motion=false`，命令桥仅打印拟发送的速度，不建立 G1 行走连接。需要实机行走时使用：

```bash
bash scripts/start.sh navigation rviz:=true enable_motion:=true
```

该开关沿用原工程的实机速度接口与数据新鲜度看门狗。G1 关节反馈桥仍只读 `rt/lowstate`。可以通过 `enable_joint_feedback:=false` 不连接该反馈，通过 `enable_robot_model:=false` 关闭模型显示。

## 时间与 TF

优先让电脑和其它设备通过 chrony/NTP 同步，并核对 MID360 点云、IMU、`/Odometry` 的 stamp。建图与 GICP 查询点云采样时刻的 TF，缺失时丢弃该帧；局部 costmap 使用点云原始 stamp 做低延迟转换。`time_offset_lidar_to_imu` 仅用于实测存在稳定固定偏差时让 FAST-LIO 修正 IMU 时间；不要把所有消息改成 `now()`。GICP 对时钟差大于其 `max_cloud_age` 的点云会拒绝匹配并报警。

启动传感器后，在另一个终端运行 `source scripts/env.sh && /usr/bin/python3 scripts/check_time_sync.py`，可以只读检查系统 NTP 状态和三路消息的时间差。当前电脑有 `systemd-timesyncd`，若配置 chrony 应先确认统一的时间源以及 MID360 本身支持的同步方式。

核心参数：`config/hardware.yaml`；生成逻辑：`scripts/generate_config.py`；地图导出：`scripts/save_occupancy_map.py`（默认）、`scripts/generate_static_map.py`（仅 PCD 回退）；GICP 节点：`ros2_ws/src/g1_navigation/src/gicp_localizer.cpp`。
