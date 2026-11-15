# 配置目录

这里保存用户配置、行为树和RViz布局。[hardware.yaml](hardware.yaml) 是日常调参入口，[camera.yaml](camera.yaml) 管理相机。以下命令在项目根目录执行：

```bash
bash scripts/start.sh config
```

修改hardware后执行该命令，再重启建图或导航。启动会检查生成文件是否过期；直接改 `generated/` 会被覆盖。

## 文件与子目录

| 位置 | 内容 | 何时修改 |
|---|---|---|
| [hardware.yaml](hardware.yaml) | 网络、地图、轮廓、速度、目标容差、规划器、DDS、评价开关 | 日常部署和调参 |
| [camera.yaml](camera.yaml) | PC2地址、相机工作空间、彩色分辨率/帧率、接收地址 | 接入或调整相机 |
| [robot_models.yaml](robot_models.yaml) | G1官方URDF、关节映射与反馈校验 | 更换G1模型版本或核对关节反馈时 |
| [bt/](bt/README.md) | Nav2单目标、多点行为树 | 修改任务流程时 |
| [rviz/](rviz/README.md) | 建图和导航界面布局 | 调整显示时 |
| [scenes/](scenes/README.md) | 三个仿真场景的尺寸、摆放、起点、工位与移动障碍 | 修改仿真布局时 |
| [generated/](generated/README.md) | 启动实际读取的生成参数 | 查看，不直接修改 |

## hardware常用参数

| 参数 | 直观含义 |
|---|---|
| `network_interface` / `host_ip` / `lidar_ip` | 电脑有线网卡 / 电脑IP / 雷达IP；系统IP需另行设置 |
| `map_name` | 读取或保存 `maps/这个名称/` |
| `robot_length` / `robot_width` | 二维规划名义框的总长、总宽，当前0.20×0.45 m；不是任意步态下的完整肢体外包 |
| `collision_guard.padding` | 原始点保护边距，也用于生成规划与脱困保护轮廓 |
| `inflation_radius` | 当前0.60 m；障碍周围增加绕行代价的半径，并非整圈禁止通行 |
| `cost_scaling_factor` | 当前5.0；越大，代价越集中在障碍附近 |
| `obstacle_min_height` / `obstacle_max_height` | 用于实时避障的离地高度上下限，单位米 |
| `gicp.min_height` / `gicp.max_height` | 用于GICP定位的离地高度上下限，单位米，独立于避障配置 |
| `max_forward_speed` / `max_yaw_speed` | 前进m/s / 转向rad/s的上限，平均速度通常更低 |
| `navigation.xy_goal_tolerance` / `yaw_goal_tolerance` | 脚下导航中心的位置误差（米）/ 最终朝向误差（弧度）；当前5 cm / 0.1 rad。控制与到达检查共用此范围；先完成刹停，再判断是否需要继续修正 |
| `navigation.blocked_wait_timeout` | 堵路等待秒数，0为持续等待，可取消或换目标 |
| `navigation.enable_backtrack_recovery` | 是否允许持续卡住后的多方向短移脱困 |
| `evaluation.enabled` / `sample_rate` | 是否记录 / 每秒采样次数，不改变控制频率 |

位置参考点、轮廓边距、定位/二维图高度差异、频率及MPPI内部默认值集中在[设计原理：参数基线](../设计原理.md#9-参数基线与调参位置)。固定默认值在 [common.py](../src/g1_nav/configuration/common.py)，生成逻辑在 [generate_config.py](../src/g1_nav/configuration/generate_config.py)。

## 规划器选择

编辑 `hardware.yaml` 的 `navigation.global_planner` 与 `navigation.local_planner`：

| 组合 | 用途 |
|---|---|
| `smac_2d` + `mppi` | 默认组合；允许避障及末段调整时横移、后退 |
| `navfn` + `mppi` | 对比不同全局路线，保留MPPI全向局部控制 |
| `smac_2d` + `rpp` 或 `navfn` + `rpp` | 简单路径跟踪对照；RPP不产生横移 |

两种全局规划器的行进路段均经过矩形轮廓复核。算法、选择依据和限制见[设计原理：规划与自然行走](../设计原理.md#4-规划与自然行走)。

## DDS选择

`dds.navigation` 管建图、导航、RViz及本机图像发布；`dds.camera` 管PC2相机与网络接收。两项统一设置为 `cyclonedds`，ROS中间件为 `rmw_cyclonedds_cpp`；无线配置入口也会在两端保持这两项一致。

修改后生成配置并重启进程；相机还需执行 `bash scripts/start.sh camera restart`。宇树SDK所用原生Cyclone DDS安装路径由 `cyclonedds_prefix` 指定。

## 相机配置

### PC2前置条件

D435i通过USB连接PC2，PC2需安装Foxy、兼容的RealSense SDK与ROS驱动，并能稳定采集。参考[宇树相机部署说明](https://support.unitree.com/home/zh/G1_developer/depth_camera_instruction)。本项目的 `camera setup` 只配置远程服务，不安装SDK或驱动。

在PC2检查现有驱动：

```bash
source /opt/ros/foxy/setup.bash
source ~/realsense_ws/install/setup.bash
ros2 pkg prefix realsense2_camera
```

服务模板加载上述环境，并加入 `/opt/ros/noetic/lib/aarch64-linux-gnu` 库路径；安装布局不同需核对[服务模板](../src/g1_nav/camera/camera_control.py)。相机被其他取流程序占用时需先释放。

### 导航电脑设置

核对 `camera.yaml` 的 `pc2`、`workspace`、`image_topic`、`receiver_address`。接收IP需与hardware中的电脑IP一致，两端ROS域相同。`color_profile` 设置采集尺寸与帧率，`display_max_fps` 设置本机转发上限，`display_timeout` 设置停帧判断时间。

配置完成后按[相机命令](../scripts/README.md#相机)安装和启停服务。相机仅供观察，不参与避障或定位。

## 无线操作端

[wireless.yaml](wireless.yaml)保存PC2登录地址、本机无线IP、PC2项目路径及容器名。退出导航后执行 `bash scripts/start.sh wireless configure` 更新两端XML并备份旧配置。机内网卡与雷达参数仍由PC2的hardware.yaml管理。[pc2.Dockerfile](pc2.Dockerfile)是原厂20.04/arm64 PC2所需的Humble环境安装清单；步骤见[部署指南](../docs/G1_PC2无线导航部署.md)。

相机默认只采彩色；camera.yaml中的深度、红外、陀螺仪、加速度计、深度对齐和点云开关按需开启后执行camera restart。读取话题与录制命令见[无线用户指南](../docs/G1_PC2用户使用.md#6-相机采集与数据读取)。
