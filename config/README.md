# 配置目录

`hardware.yaml` 是日常调整的源配置。修改后执行 `/usr/bin/python3 scripts/generate_config.py`，再执行 `bash scripts/start.sh check`。生成器输出 `MID360_config.json`、`fastlio.yaml`、`rtabmap_mapping.yaml`、`gicp_localization.yaml`、`nav2.yaml` 和 `generated_state.json`，不要只修改这些生成文件。

`hardware.yaml` 包含网络、雷达/IMU 外参、G1 footprint、碰撞高度、`vx/vy/wz` 限制、FAST-LIO 时间偏差、静态图三维持久性/应急 PCD 投影参数和 GICP 匹配负载/验收阈值。`robot_models.yaml`、行为树 XML、RViz 配置与导航指标配置独立维护。

默认静态 PGM 采用 RTAB-Map `Grid/CellSize` 的 5 cm 栅格。`static_map.persistence_voxel_size`、`min_keyframe_observations`、`min_occupancy_ratio` 控制桌椅恢复和动态人影过滤；`static_map.resolution=0.04`、`inflate_cells=0` 只用于缺少数据库时的 PCD 应急投影。Nav2 的 `inflation_layer` 根据 footprint 和 `inflation_radius` 计算通行余量。不要同时在 PGM 和 costmap 中加大膨胀，否则窄通道会被重复占用。

建图使用 RTAB-Map 的 ICP 回环和图优化。导航定位只加载 `maps/<map_name>/map.pcd`，由 GICP 发布 `map → odom`。默认二维图 `map.pgm` 和 `map.yaml` 由 `scripts/save_occupancy_map.py` 结合 RTAB-Map 射线栅格、优化位姿、数据库三维占用/扫空记录与 PCD 生成；`scripts/generate_static_map.py` 只在无数据库时作为 PCD 回退。Nav2 全局图只包含静态层和膨胀层；局部图读取 `/livox/points` 的 PointCloud2，按碰撞高度标记障碍并使用 footprint 和膨胀层。

控制器为 MPPI Omni，规划器为 SmacPlanner2D。若实机 CPU 吃紧，先降低 `scripts/generate_config.py` 中 MPPI 的 `batch_size`，或增大 `hardware.yaml` 中 GICP 的 `min_match_interval`、体素大小；每次修改后重新生成配置。GICP 使用 PCL，未使用 NDT_OMP 编译选项。

`navigation.rviz` 包含左侧 D455 Camera 画面和可旋转的 3D 跟随视角。`d455_camera.yaml` 只在 `enable_d455_camera:=true` 时用于本机 USB 相机驱动。`d455_mount.yaml` 是参考项目中立位的估算 TF，只有 `enable_d455_mount_tf:=true` 时才发布；先按实际安装标定。MPPI 轨迹 Marker 可视化在 `generate_config.py` 中按 20 条轨迹、5 个轨迹点的步长采样。
