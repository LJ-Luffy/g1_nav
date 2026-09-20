# `scripts` 目录说明

本目录包含项目入口、配置生成、启动公共逻辑、运行时适配节点、诊断工具和地图保存工具。

## 主要调用关系

```text
start.sh
  `-- source env.sh
      |-- check      -> check_offline.py
      |-- mapping    -> ../launch/mapping.launch.py
      |                   `-- launch_common.py
      |                       |-- Livox 驱动
      |                       |-- FAST-LIO
      |                       |-- odom_adapter.py
      |                       `-- 点云转 /scan
      `-- navigation -> ../launch/navigation.launch.py
                          |-- launch_common.py 的前端和 RTAB-Map 定位
                          |-- Nav2 节点
                          |-- g1_cmd_bridge.py
                          |-- unitree_joint_state_bridge.py
                          |-- robot_state_publisher + 官方模型
                          `-- navigation_metrics.py

generate_config.py -> common.py -> ../config/ 下的各个生成配置

check_direct_lidar.sh -> env.sh + Livox 驱动 + query_mid360_destination.py
save_map.sh           -> env.sh + Nav2 map_saver + save_cloud.py
install_sdk.sh        -> hardware.yaml 中的 Cyclone DDS 路径
```

## 各文件的作用

| 文件 | 作用 | 是否会连接硬件/发送运动指令 |
| --- | --- | --- |
| `start.sh` | 统一入口，分派 `check`、`mapping`、`navigation` | 由所选模式决定 |
| `env.sh` | 加载 ROS 2、项目工作空间和 `ROS_DOMAIN_ID` | 否 |
| `common.py` | 配置读取/校验、旋转矩阵、四元数及基座位姿转换 | 否 |
| `generate_config.py` | 读取 `hardware.yaml` 和上游模板，生成 Livox、FAST-LIO、RTAB-Map 和 Nav2 配置 | 否 |
| `launch_common.py` | 两个 launch 文件共用的启动逻辑：配置就绪检查、传感器前端、RTAB-Map、RViz | 启动时会连接雷达，本文件本身不发送运动指令 |
| `odom_adapter.py` | 将 FAST-LIO `/Odometry` 及传感器坐标转换为 `/odom`、`base_link`、`base_footprint` 和 TF | 否 |
| `g1_cmd_bridge.py` | 检查指令/里程计/扫描/定位新鲜度，限幅后把 `/cmd_vel` 转为 G1 `SetVelocity` | 只有 `dry_run=false`（即 `enable_motion=true`）时会连接并发送 |
| `unitree_joint_state_bridge.py` | 只读订阅 `rt/lowstate`，校验 CRC/机型/PR 模式后发布 `/joint_states` 和 `/robot_state_source` | 默认导航时建立只读 DDS；从不创建命令发布者 |
| `navigation_metrics.py` | 按 goal UUID 去重统计单/多目标导航结果、耗时、里程、路径、恢复和定位异常 | 否 |
| `check_offline.py` | 检查格式、生成状态、ROS 包、动态库、SDK 导入和 launch 解析 | 否 |
| `check_direct_lidar.sh` | 短暂启动本机 Livox 驱动，查询数据目的地址并等待一帧点云和 IMU | 会连接雷达，不连接 G1 行走接口 |
| `query_mid360_destination.py` | 通过 MID-360 UDP 控制协议只读查询点云/IMU 实际接收地址 | 会发送只读查询，不改雷达配置 |
| `save_map.sh` | 保存 RTAB-Map 二维地图，再调用 `save_cloud.py` 导出三维点云 | 需要已运行的建图节点，不发送运动指令 |
| `save_cloud.py` | 请求 RTAB-Map 发布优化点云并写为 ASCII PCD | 否 |
| `install_sdk.sh` | 编译/安装指定 Cyclone DDS Python 绑定和项目内的宇树 SDK | 只安装和导入，不初始化 DDS 通道 |
| `README.md` | 本目录的脚本关系、职责和修改入口说明 | 否 |

`__pycache__` 是 Python 生成的字节码缓存；`.git`、`.agents`、`.codex` 是开发/工具元数据，都不参与机器人运行链路。

## 想改某类行为时去哪里

| 想修改的内容 | 应修改的文件 | 说明 |
| --- | --- | --- |
| 网络、外参、轮廓、扫描范围、速度、超时 | `../config/hardware.yaml` | 不要把这些日常参数硬编码到脚本里 |
| FAST-LIO、RTAB-Map、Nav2 的持久算法参数 | `generate_config.py` | 改后必须重新运行生成脚本 |
| Nav2 全局规划器 | `generate_config.py` 的 `planner_server` 部分 | 当前是 NavfnPlanner + A* |
| Nav2 局部规划/控制器 | `generate_config.py` 的 `controller_server`/`FollowPath` 部分 | 当前是 DWBLocalPlanner |
| 导航行为树、重规划频率、恢复逻辑 | `../config/navigate.xml` 和 `navigate_through_poses.xml` | 目前每秒请求一次全局路径，未加恢复行为 |
| 建图/导航启动哪些节点 | `../launch/mapping.launch.py` / `navigation.launch.py` | `start.sh` 只负责分派到这两个入口 |
| Livox 驱动节点参数 | `launch_common.py` 的 `frontend()` | 包括 `xfer_format`、`publish_freq`、`frame_id` 等 |
| 点云转二维 `/scan` | `launch_common.py` 的 `frontend()` | 角度分辨率、扫描周期和 TF 容差在这里；高度/距离从 `hardware.yaml` 读取 |
| FAST-LIO 里程计到机器人坐标的换算 | `odom_adapter.py` | 包括 TF、速度低通滤波和协方差下限 |
| G1 最终速度限幅、数据有效性、FSM 和发送频率 | `g1_cmd_bridge.py` | 速度上限和超时值本身仍在 `hardware.yaml` |
| 导航指标算法、CSV 字段或汇总公式 | `navigation_metrics.py` | 日常阈值和输出位置在 `../config/navigation_metrics.yaml` |
| 离线检查项目 | `check_offline.py` | 此脚本不应增加会连接雷达或 G1 的操作 |
| 直连雷达检查的等待时间/启动参数 | `check_direct_lidar.sh` | 仅影响诊断流程 |
| MID-360 目的地址查询的 IP/端口/重试 | `query_mid360_destination.py` 的命令行参数和默认值 | 独立运行可传 `--host-ip`、`--lidar-ip`、`--cmd-port` |
| 地图保存话题、超时或 PCD 格式 | `save_map.sh` / `save_cloud.py` | 保存目录名仍从 `hardware.yaml` 读取 |
| SDK 版本或安装方式 | `install_sdk.sh` | Cyclone DDS 安装根目录在 `hardware.yaml` |

机器人可视化由 `config/robot_models.yaml` 数据驱动。当前 profile 是官方 G1 29-DOF rev_1_0；桥接代码可复用到 H2，但 H2 profile 在取得实机型号、官方模型和标定前保持禁用。

> 注意：`query_mid360_destination.py` 的 IP 默认值目前是脚本内独立定义的，不会自动读取 `hardware.yaml`。`check_direct_lidar.sh` 调用它时没有传 IP 参数；如果更换了雷达网段，除了修改 `hardware.yaml` 并重新生成配置，还要同步处理该查询脚本的默认值或调用参数。

## 常用操作

```bash
# 修改 hardware.yaml 或生成逻辑后
/usr/bin/python3 scripts/generate_config.py

# 只读离线检查
bash scripts/start.sh check

# 雷达直连检查（会连接雷达，不会控制 G1）
bash scripts/check_direct_lidar.sh

# 建图
bash scripts/start.sh mapping rviz:=true

# 导航模拟输出，不连接 G1 速度接口
bash scripts/start.sh navigation rviz:=true

# 查看导航指标实时 JSON（在另一个终端中执行）
source scripts/env.sh
ros2 topic echo /navigation_metrics

# 显式开启真实行走
bash scripts/start.sh navigation rviz:=true enable_motion:=true

# 本次导航不启动指标节点
bash scripts/start.sh navigation enable_metrics:=false
```
