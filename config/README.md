# `config` 目录说明

本目录同时包含「手工维护的源配置」和「脚本生成的运行配置」。日常调参前先确认文件类型，否则手工修改可能在下次生成时被覆盖。

## 配置生成关系

```text
hardware.yaml                              # 本项目的硬件与安全参数源
FAST_LIO_ROS2/config/mid360.yaml            # FAST-LIO 上游模板
livox_ros_driver2/config/MID360s_config.json # Livox 上游模板
/opt/ros/.../nav2_params.yaml               # ROS 2 系统的 Nav2 默认模板
                  |
                  v
       ../scripts/generate_config.py
                  |
                  +-- MID360_config.json
                  +-- fastlio.yaml
                  +-- rtabmap_mapping.yaml
                  +-- rtabmap_localization.yaml
                  +-- nav2.yaml
                  `-- generated_state.json
```

`navigation_metrics.yaml`、`navigate.xml`、`navigate_through_poses.xml` 和两个 RViz 文件不由生成脚本覆盖，可直接维护。

## 各文件的作用

| 文件 | 类型 | 作用 | 是否建议直接修改 |
| --- | --- | --- | --- |
| `hardware.yaml` | 源配置 | 网络、雷达/IMU 外参、轮廓、扫描范围、速度和安全超时 | 是，日常主要修改此文件 |
| `MID360_config.json` | 生成文件 | Livox 驱动的雷达 IP、本机接收 IP、UDP 端口及雷达模式 | 否 |
| `fastlio.yaml` | 生成文件 | FAST-LIO 预处理、IMU/LiDAR 外参、滤波和发布参数 | 否 |
| `rtabmap_mapping.yaml` | 生成文件 | RTAB-Map 三维建图模式 | 否 |
| `rtabmap_localization.yaml` | 生成文件 | RTAB-Map 读取现有数据库的定位模式 | 否 |
| `nav2.yaml` | 生成文件 | 全局规划、局部控制、代价地图、地图服务和速度平滑 | 否，可用于查看最终生效值 |
| `generated_state.json` | 生成状态 | 记录项目绝对路径和 `hardware.yaml` 摘要，用于防止启动过期配置 | 否 |
| `navigation_metrics.yaml` | 手工维护 | 导航成功率、里程、路径和定位健康统计的输出及判定参数 | 是 |
| `navigate.xml` | 手工维护 | Nav2 单目标导航行为树，当前为周期性规划后跟踪路径 | 是 |
| `navigate_through_poses.xml` | 手工维护 | Nav2 多目标点导航行为树 | 是 |
| `mapping.rviz` | 手工维护 | 建图时的 RViz 显示布局 | 是 |
| `navigation.rviz` | 手工维护 | 定位导航时的 RViz 显示布局 | 是 |
| `README.md` | 手工维护 | 本目录的文件关系和调参入口说明 | 是 |

## 想改某类参数时去哪里

| 想修改的内容 | 应修改的源文件 | 说明 |
| --- | --- | --- |
| 网卡名称、电脑 IP、雷达 IP | `hardware.yaml` | 修改后重新生成配置；文件不会自动给网卡设置 IP |
| ROS Domain ID、Cyclone DDS 安装路径 | `hardware.yaml` | 分别供 ROS 2 节点发现和宇树 SDK 使用 |
| 地图名称/地图目录 | `hardware.yaml` 的 `map_name` | 最终对应 `../maps/<map_name>/` |
| 雷达安装角度、IMU 高度/位置 | `hardware.yaml` | 由 `odom_adapter.py` 用于生成机器人 TF 和 `/odom` |
| MID-360 内部 LiDAR-IMU 外参 | `hardware.yaml` | 同时写入 FAST-LIO 和静态 TF，不要和机身安装角重复 |
| 机器人轮廓、障碍膀胀半径 | `hardware.yaml` | 传递到 Nav2 局部/全局代价地图 |
| 障碍高度、扫描远近范围 | `hardware.yaml` | 影响 FAST-LIO、`/scan`、RTAB-Map 和 Nav2 |
| 最大前进/旋转速度、加速度 | `hardware.yaml` | 写入 DWB、速度平滑器，速度上限还会在 G1 速度桥中再限幅 |
| 指令、里程计、扫描、定位超时 | `hardware.yaml` | 供 `g1_cmd_bridge.py` 的运动安全看门狗使用 |
| 成功率分母、指标输出目录、里程跳变阈值、定位健康阈值 | `navigation_metrics.yaml` | 供 `navigation_metrics.py` 使用，修改后重启导航即可 |
| FAST-LIO 滤波、体素、噪声、迭代等算法参数 | `../scripts/generate_config.py` 中 FAST-LIO 部分 | 默认值来自 `../ros2_ws/src/FAST_LIO_ROS2/config/mid360.yaml` |
| Livox UDP 端口、扫描模式、点数据类型 | `../scripts/generate_config.py` 中 Livox 部分 | 默认值来自 `../ros2_ws/src/livox_ros_driver2/config/MID360s_config.json` |
| RTAB-Map ICP、回环、栅格、更新阈值 | `../scripts/generate_config.py` 中 `shared`/`mapping`/`localization` 部分 | 不要只改两个生成 YAML |
| Nav2 全局规划器或 A*/Dijkstra 参数 | `../scripts/generate_config.py` 中 `planner_server` 部分 | 当前插件为 `NavfnPlanner`，`use_astar=true` |
| Nav2 局部规划/路径跟踪 | `../scripts/generate_config.py` 中 `controller_server`/`FollowPath` 部分 | 当前插件为 `DWBLocalPlanner` |
| 局部/全局代价地图尺寸、分辨率、图层 | `../scripts/generate_config.py` 中 `local_costmap`/`global_costmap` 部分 | 轮廓、膀胀半径和扫描范围仍从 `hardware.yaml` 取值 |
| 重规划频率、导航节点顺序、恢复行为 | `navigate.xml` / `navigate_through_poses.xml` | 当前行为树很精简，没有配置恢复节点 |
| Livox ROS 发布频率、输出格式、frame ID | `../scripts/launch_common.py` 的 `frontend()` | 这些是驱动节点启动参数，不在 `MID360_config.json` 中 |
| RViz 固定坐标系、颜色、显示话题 | `mapping.rviz` / `navigation.rviz` | 可在 RViz 中调好后覆盖保存 |

## 修改后的标准流程

修改 `hardware.yaml` 或 `../scripts/generate_config.py` 后执行：

```bash
cd /home/luffy/g1_slam_nav
/usr/bin/python3 scripts/generate_config.py
bash scripts/start.sh check
```

只修改导航指标配置、行为树 XML 或 RViz 布局时不需要重新生成，重启对应节点即可。

> 注意：`generated_state.json` 只跟踪 `hardware.yaml` 的摘要。如果改了 `generate_config.py` 中的算法参数，即使检查没有报「源配置已修改」，也必须主动重新运行生成脚本。
