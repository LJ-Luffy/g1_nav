# G1 三维建图与导航：使用文档

适用环境：Ubuntu 22.04、ROS 2 Humble、G1 原装 Livox 雷达。实机网络发现应答中的设备类型为 35，Livox SDK2 对应的配置名为 `Mid360s`。

## 先认识这几个目录

```text
~/g1_slam_nav/
├── config/hardware.yaml       # 日常修改的硬件和导航参数
├── config/robot_models.yaml   # 官方模型、TF 根节点和低状态关节映射
├── config/MID360_config.json  # 生成的雷达直连配置
├── launch/                     # 建图与导航启动文件
├── ros2_ws/src/                # FAST-LIO 和 Livox ROS 2 驱动
│   └── g1_description/         # 固定版本的宇树官方 G1 URDF 与原始 mesh
├── scripts/                    # 检查、生成配置、启动、保存地图
├── maps/room_01/               # 真实建图后保存 map.db、map.yaml、map.pcd
└── unitree_sdk2_python/        # 导航行走时使用的宇树 SDK
```

`scripts/start.sh` 会自动加载 ROS 2 Humble 和项目工作空间，并设置本项目的 ROS 域。用它启动时，不需要每次手动执行 `source`、`export CYCLONEDDS_HOME` 或 `export LD_LIBRARY_PATH`。只有在**另开终端手动执行 `ros2 topic ...`** 时，才在那个终端运行 `source ~/g1_slam_nav/scripts/env.sh`。

## 1. 不连接 G1 时也可检查软件

```bash
cd ~/g1_slam_nav
bash scripts/start.sh check
```

输出“离线软件准备通过”只说明包、动态库、SDK 导入、配置文件和启动文件可用；它**不会连接雷达，也不会发送行走指令**。若修改了 `config/hardware.yaml`，先按第 3 步重新生成配置，再运行这项检查。

## 2. G1 开机后，先检查雷达能否直发电脑

G1 与电脑通过网线连接，电脑有线网卡应为 `enp0s31f6`、地址 `192.168.123.222/24`，雷达地址为 `192.168.123.120`。先确认网卡和雷达可达：

```bash
ip -br -4 addr show enp0s31f6
ping -c 3 192.168.123.120
```

随后只运行传感器检查：

```bash
cd ~/g1_slam_nav
bash scripts/check_direct_lidar.sh
```

脚本启动**本机 Livox 驱动**，读取雷达当前的点云与 IMU 接收地址，等待一帧 `/livox/lidar` 和 `/livox/imu`，然后退出；它不发送 G1 行走指令。通过时会显示点云点数和 IMU 时间。若失败，重点看两次“接收地址”：

- 如果仍是 `192.168.123.161`，说明雷达此刻仍向 G1 内部电脑发送，不能把“驱动初始化成功”当作直连成功。
- 如果是 `192.168.123.222`，雷达已指向这台电脑，下一步检查电脑有线网卡是否收到从雷达发出的 UDP 数据和驱动日志。
- 如果查询超时，先确认雷达开机、网线、网卡地址和雷达 IP；超时本身不能证明雷达没有发点云。

2026-09-15 已通过本项检查：点云接收地址和 IMU 接收地址均为 `192.168.123.222`，本机收到一帧含 20,064 点的点云和一帧 IMU。以后每次开机仍可重做这项检查。

## 3. 确认安装与机器人尺寸，生成配置

编辑 `config/hardware.yaml`。至少核实以下三项：

| 参数 | 本项目中的含义 | 当前状态 |
| --- | --- | --- |
| `mount_rpy_deg` | MID-360 内置 IMU 坐标轴相对机器人前、左、上的旋转，单位为度 | Unitree 官方 G1 rev_1_0 URDF 值 `[180.0, 2.929, 0.0]` |
| `imu_position_in_base` | 内置 IMU 相对双脚地面中心的前后、左右偏移和高度，单位米 | 由官方 G1 默认站姿和 MID-360 内部外参推导为 `[0.009560, -0.023260, 1.308934]` |
| `footprint` | 机器人站立时在地面的投影多边形，单位米 | 按官方宽×厚 `0.45×0.20 m` 建模 |

`mount_rpy_deg`、`imu_position_in_base` 和 `footprint` 当前使用 [Unitree 官方 G1 模型](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)与[官方站立尺寸](https://www.unitree.com/cn/g1/)。其中 IMU 位置是默认站姿下的名义值；G1 行走时躯干高度和姿态会变化，因此更换这一数值后必须重新实机核对。

当前可视化型号明确为官方 `g1_29dof_rev_1_0`（`mode_machine=5`、29 自由度）。模型来源提交、原始 URDF 哈希和许可证记录在 `ros2_ws/src/g1_description/UPSTREAM.md`。首次加入模型包或清理工作空间后需要构建：

```bash
cd ~/g1_slam_nav/ros2_ws
colcon build --symlink-install --packages-select g1_description
```

`lidar_in_imu_translation` 与 `lidar_in_imu_rotation` 是雷达**内部**点云到内置 IMU 的外参。现用的平移和旋转与[Livox Mid-360S 用户手册](https://www.livoxtech.com/mid-360s/downloads)给出的 IMU 位置和坐标轴方向相符；它们不用于表达“雷达在 G1 头部怎么安装”。`inflation_radius`、障碍高度和速度上限是导航调试参数，可根据实际导航表现继续调整。

确认网络、安装方向、IMU 位置和占地轮廓后，把 `hardware_verified` 改为 `true`，重新生成配置并检查：

```bash
cd ~/g1_slam_nav
/usr/bin/python3 scripts/generate_config.py
bash scripts/start.sh check
```

每次改 `hardware.yaml` 都要重新运行生成脚本。`MID360_config.json`、`fastlio.yaml` 和 `nav2.yaml` 是生成文件；不要只改它们而忘记源文件。

## 4. 三维建图

前提：第 2 步确认本机收到点云和 IMU；第 3 步完成实机参数确认，且电脑网卡仍有 `.222` 地址。启动：

```bash
cd ~/g1_slam_nav
bash scripts/start.sh mapping rviz:=true
```

建图程序会同时启动本机 Livox 驱动、FAST-LIO、里程计和坐标转换、三维点云转二维扫描、RTAB-Map 建图以及 RViz。预期可以看到点云和机器人轨迹，地图随实际移动逐步建立。关键话题为 `/livox/lidar`、`/livox/imu`、`/Odometry`、`/odom`、`/cloud_registered_body`、`/scan` 和 `/rtabmap/map`。若画面方向、里程计或地图明显异常，应先停下并复查安装坐标。

## 5. 保存地图

保持建图终端继续运行，在第二个终端执行：

```bash
cd ~/g1_slam_nav
bash scripts/save_map.sh
```

脚本尝试保存导航地图 `maps/room_01/map.yaml` 及地图图片，并导出三维点云 `maps/room_01/map.pcd`。脚本完成后回到建图终端按 `Ctrl+C`，让 RTAB-Map 正常关闭并保存 `map.db`。下一步导航要求同一地图目录中至少有 `map.db` 和 `map.yaml`；若任一文件缺失，先处理保存问题。第一次建图前该目录为空是正常的。

## 6. 导航模拟输出模式

地图保存完成后，先使用默认的模拟输出模式：

```bash
cd ~/g1_slam_nav
bash scripts/start.sh navigation rviz:=true
```

这会启动本机雷达、FAST-LIO、RTAB-Map 地图定位、Nav2、官方 G1 模型和 RViz。`enable_motion` 默认为 `false`，因此 G1 速度接口只显示拟输出速度，**不会创建运动客户端或发送运动指令**。为了显示真实步态，默认另有一个只读节点订阅 Unitree `rt/lowstate`；它不会发布 `lowcmd` 或 `arm_sdk`。

模型和状态来源可这样检查：

```bash
source ~/g1_slam_nav/scripts/env.sh
ros2 topic echo /robot_state_source
ros2 topic hz /joint_states
```

状态为 `REAL` 才表示 RViz 正在显示真实反馈。没有实机数据时显示零位静态模型并报告 `STATIC`；反馈中断后保持最后一次真实姿态并报告 `STALE`。若实机的 `mode_machine` 不是 5，或者脚踝状态为不能直接对应 URDF 的 AB 模式，节点会拒绝伪装成真实关节角并明确报警。

只查看静态模型、不连接低状态 DDS：

```bash
bash scripts/start.sh navigation rviz:=true enable_joint_feedback:=false
```

完全关闭机器人模型相关节点：

```bash
bash scripts/start.sh navigation rviz:=true enable_robot_model:=false
```

不启动雷达和导航、只做静态模型/TF 检查：

```bash
source ~/g1_slam_nav/scripts/env.sh
ros2 launch ~/g1_slam_nav/launch/robot_visualization.launch.py rviz:=true
```

先检查地图、定位、`/scan`、规划路径和拟输出速度是否合理。没有定位、扫描或里程计时，拟输出应为零。

## 7. 真实导航

在地图、定位、实时扫描、速度方向和 G1 高层行走状态都经过实机确认后，在空旷场地、低速条件下显式启用行走接口：

```bash
cd ~/g1_slam_nav
bash scripts/start.sh navigation rviz:=true enable_motion:=true
```

这个命令会在 G1 收到 Nav2 目标后调用行走接口。程序会检查 G1 行走服务状态，并把线速度和转速限制在 `hardware.yaml` 设置的上限内。实机运行时应有人操作遥控器并能随时停止机器人。正常结束时按 `Ctrl+C`，速度适配器会尝试发送零速度。

## 8. 查看导航成功率和运行指标

导航启动时默认同时启动 `scripts/navigation_metrics.py`，模拟输出和真实行走模式都会统计。每次单目标或多目标导航进入最终状态后，节点会按 goal UUID 去重记录：

- `succeeded`、`aborted`、`canceled` 数量及成功率；
- 导航耗时、实际行驶里程、平均速度；
- 首次/最新全局路径长度、重规划次数和路径效率；
- 最后剩余距离、恢复次数和连续定位异常次数。

默认不把人工取消计入失败，即「成功率 = 成功数 / (成功数 + 失败数)」；可在 `config/navigation_metrics.yaml` 中调整。路径效率定义为「首次规划路径长度 / 实际行驶里程」。

实时查看 JSON 汇总：

```bash
source ~/g1_slam_nav/scripts/env.sh
ros2 topic echo /navigation_metrics
```

历史结果保存为：

```text
metrics/navigation_runs.csv       # 每个导航目标一行
metrics/navigation_summary.json   # 累计汇总
```

导航终端也会在每个目标结束时打印结果、耗时、里程和累计成功率。如果某次不需要统计，使用：

```bash
bash scripts/start.sh navigation rviz:=true enable_metrics:=false
```

要为新的实验保留独立结果时，优先修改 `navigation_metrics.yaml` 的 `output_directory`。不要在导航已自动启动指标节点时再手动启动第二个实例；程序会使用文件锁防止两个进程同时写入。

## 常见停止点

| 提示或现象 | 先检查什么 |
| --- | --- |
| `check` 报配置已修改或生成文件缺失 | 运行 `/usr/bin/python3 scripts/generate_config.py`，再执行 `check` |
| 建图被 `hardware_verified=false` 拦住 | `hardware.yaml` 中的安装方向、IMU 位置和轮廓仍需确认 |
| 驱动日志只有 `Init lds lidar success!`，没有点云 | 它仅证明软件初始化；运行 `check_direct_lidar.sh` 查看雷达实际发送地址 |
| 导航报没有真实地图 | 检查 `maps/room_01/map.db` 和 `map.yaml` 是否都已保存 |
| 导航有路径但机器人不走 | 默认 `enable_motion=false`；确认干运行与实机条件后才显式开启真实行走 |
| 行走服务未就绪或速度一直为零 | 检查 G1 高层行走状态，以及定位、扫描、里程计和命令是否有效 |
| RViz 有模型但姿态不动 | 查看 `/robot_state_source`；`STATIC/STALE` 不是实时步态，检查网卡、`rt/lowstate`、`mode_machine=5` 和 `mode_pr=0` |
| RobotModel 报 mesh 无法加载 | 重新构建 `g1_description`，并确认启动前加载了 `ros2_ws/install/setup.bash` |

## H2 预留接口

低状态桥不写死 G1 关节名，而是读取 `config/robot_models.yaml` 的 profile；文件中已保留 H2 接口元数据。未来 H2 必须依据实际 `mode_machine` 加入对应的官方 URDF/mesh、31 关节映射、雷达外参、占地轮廓和速度适配器。完成这些实机参数前，`robot_profile:=h2` 会明确拒绝启动，避免套用 G1 几何或控制参数。
