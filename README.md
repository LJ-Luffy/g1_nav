# G1 建图与导航

宇树 G1 29DOF 的雷达建图、定点导航与动态避障项目，支持 D435i 画面、地图标定点、导航评价及 Gazebo / MuJoCo 仿真。

规划器、雷达处理与脱困的整体流程见[导航逻辑速览](设计原理.md#当前导航逻辑速览)。

导航电脑使用 **Ubuntu 22.04 + ROS 2 Humble**；实机搭载 **MID360S**。可选相机通过 USB 接 G1 PC2（Ubuntu 20.04 + ROS 2 Foxy）。

G1 PC2无线操作：[部署说明](docs/G1_PC2无线导航部署.md) · [使用说明](docs/G1_PC2用户使用.md)。包含有线配网、建图、标定点导航、相机数据和两端记录。

[首次部署](#1-首次部署) · [配置](#2-连接与配置) · [建图](#3-建图与保存) · [导航](#4-实机导航) · [标定点](#5-保存和使用标定点) · [相机](#6-相机) · [仿真](#7-仿真) · [报告](#8-查看测试报告)

以下命令在**自己的导航电脑**执行，默认项目目录为 `~/g1_nav`。新终端先执行 `cd ~/g1_nav`；`start.sh` 会自动加载 ROS 和工作空间。已部署的电脑从第2节开始。

## 1. 首次部署

先按 [ROS 官方说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 **Humble Desktop**，再下载项目与依赖：

```bash
git clone --recurse-submodules https://github.com/LJ-Luffy/g1_nav.git ~/g1_nav
cd ~/g1_nav
sudo apt update
sudo apt install build-essential cmake git libssl-dev libapr1-dev libeigen3-dev libpcl-dev \
  python3-dev python3-pip python3-setuptools python3-wheel python3-venv \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  python3-opencv python3-matplotlib nlohmann-json3-dev \
  ros-humble-ament-cmake-python ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rtabmap-ros \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-robot-state-publisher \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2 ros-humble-rviz-default-plugins
```

已有项目时，用 `git submodule update --init --recursive` 补齐子模块。然后依次完成 [SDK 安装与编译](docs/build.md#首次编译前安装-sdk)，其中包含 Livox-SDK2、宇树 Python SDK 和完整编译命令。需要 Gazebo 时，在编译前先安装：

```bash
sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6-dev
```

SDK 装好后，在项目根目录编译并生成配置：

```bash
bash scripts/start.sh build
bash scripts/start.sh config
```

构建缓存位于 `~/.cache/g1_nav/workspaces/`，不用手动切换工作空间。

## 2. 连接与配置

电脑通过网线连接 G1，将有线地址设到机器人网段，例如 `192.168.123.222/24`。用 `ip -br address` 查看网卡名，编辑 [config/hardware.yaml](config/hardware.yaml)：

| 设置 | 填写内容 |
|---|---|
| `network_interface` / `host_ip` / `lidar_ip` | 电脑有线网卡 / 电脑有线 IP / 雷达 IP |
| `map_name` | 使用或保存的地图目录名，例如 `room_01` |
| `robot_length` / `robot_width` | 基础占用范围的总长、总宽，单位米，携物时也要覆盖物体 |
| `max_forward_speed` / `max_yaw_speed` | 前进速度上限（m/s）/ 转向速度上限（rad/s） |
| `navigation.xy_goal_tolerance` / `yaw_goal_tolerance` | 到达位置容差（米）/ 朝向容差（弧度） |
| `hardware_verified` | 核对网络、安装外参和尺寸后设为 `true` |

修改后执行，再重启建图或导航：

```bash
bash scripts/start.sh config
```

配置文件不会代替系统网卡设置。DDS 默认均为 CycloneDDS；规划器选择、相机设置见 [配置说明](config/README.md)。更换雷达安装方式需核对 [安装外参](设计原理.md#雷达安装外参的来源) 和 [机器人型号](config/robot_models.yaml)。

## 3. 建图与保存

新场地先在 `hardware.yaml` 设置新的 `map_name`，避免覆盖已有场地。

PC2运行建图、本机无线显示时，在本机项目目录执行 `bash scripts/start.sh wireless view --mapping`；PC2启动与保存步骤见[无线建图说明](docs/G1_PC2用户使用.md#5-建图和切换地图)。

```bash
# 终端一：启动建图，用遥控器带机器人覆盖环境
bash scripts/start.sh mapping sigterm_timeout:=60

# 终端二：保持建图运行，机器人停稳后保存
bash scripts/start.sh save
```

看到保存成功后，在终端一按 **Ctrl+C**，等待数据库写入完成。地图保存在 `maps/<map_name>/`：`map.pcd` 用于定位，`map.pgm` + `map.yaml` 用于二维规划，`map.db` 保留建图记录。

已有数据库重新生成二维图：**先退出建图**，再运行 `bash scripts/start.sh save --offline`。其他导出选项、地图切换和点位失效说明见 [maps/README.md](maps/README.md)。

## 4. 实机导航

先选择一种启动方式，**同一时间只运行一个导航程序**：

```bash
# 检查定位、地图和规划；不向实机发送运动速度
bash scripts/start.sh navigation

# 实机导航：机器人须已用遥控器进入可行走状态
bash scripts/start.sh navigation enable_motion:=true
```

支持常规运控和走跑运控的已允许 FSM；项目检查当前模式，不替你切换。首次实机启动前确认机器人站稳、吊带已解开且附件收好。

同位置重启会尝试恢复并用雷达验证上次定位；成功匹配后，当前地图目录自动保存一份 `.localization_pose.json`。搬动到较远位置或恢复失败时，需重新给出初始位置。定位恢复与使用标定点导航均不要求打开RViz，验证规则见[定位原理](设计原理.md#2-定位与坐标系)。

RViz 操作：

1. 核对机器人在地图中的位置；位置不对时，用 **2D Pose Estimate** 拖出实际位置与朝向。
2. 用 **2D Goal Pose** 拖出目标位置与最终朝向，松开后开始导航。
3. 只有绿色 **ARRIVED** 表示到达；**WAITING / RECOVERING** 仍在等待或脱困。机器人停住不一定已完成任务。

导航会自动启动相机。临时不用时追加 `camera:=false`；不打开 RViz 追加 `rviz:=false`。结束按 **Ctrl+C**，等待报告生成后再关终端。显示项与工具见 [RViz 说明](config/rviz/README.md)。

## 5. 保存和使用标定点

标定点就是地图中保存的“位置 + 朝向”，例如实验台 `bench_a`、出发点 `home`。**保存点位不会让机器人移动；`go` 才会发送导航目标。**

先启动导航，在另一终端执行。下面以“保存出发点，再标定实验台”为例：

```bash
# 机器人停稳在出发点：保存它当前的定位位置和朝向
bash scripts/start.sh points capture home

# 执行后，在 RViz 顶部选 Mark Station，拖出实验台前的位置和朝向
bash scripts/start.sh points teach bench_a

# 查看刚保存的点
bash scripts/start.sh points list

# 前往实验台；成功后停在 bench_a，不会自动回 home
bash scripts/start.sh points go bench_a

# 需要返回时再执行
bash scripts/start.sh points go home
```

`capture` 保存机器人当前站位；`teach` 保存你在地图上指定的站位。位置需在可站立的空地，不能点在桌面或墙内。实机要移动，导航必须以 `enable_motion:=true` 启动。

| 其他操作 | 命令 |
|---|---|
| 直接输入 x=1.2 m、y=2.0 m、朝向90° | `bash scripts/start.sh points set bench_a 1.2 2.0 90` |
| 覆盖已有点 | 在 `teach`、`capture` 或 `set` 命令末尾加 `--replace` |
| 往返复测3轮 | `bash scripts/start.sh points go bench_a home --repeat 3` |
| 每个点到达后停5秒 | 在 `go` 命令末尾加 `--pause 5`（默认2秒） |
| 仿真中使用以上命令 | 在 `points` 后、子命令前加 `--simulation` |

“往返3轮”实际执行 **bench_a → home → bench_a → home → bench_a → home**，共6个目标；每点到达后才发下一个，失败停止序列。点位保存在 `maps/<map_name>/stations.yaml`，重新建图后需备份旧文件并重新标定，见 [地图说明](maps/README.md#标定点与地图绑定)。

上层化学实验程序可调用 `points go bench_a`，等待成功返回后再进行实验操作；成功返回码为0，失败为1，中断为130。最小 Python 示例见 [上层程序调用](scripts/README.md#上层程序调用)。

## 6. 相机

PC2 先具备可正常采集的 Foxy、RealSense SDK 和 ROS 驱动；核对 [config/camera.yaml](config/camera.yaml) 的 PC2 地址、工作空间、图像话题及电脑接收地址。首次配置：

```bash
bash scripts/start.sh camera setup
```

按终端提示输入 PC2 登录和 sudo 密码。以后在自己电脑启停：

```bash
bash scripts/start.sh camera start
bash scripts/start.sh camera status
bash scripts/start.sh camera logs
bash scripts/start.sh camera restart
bash scripts/start.sh camera stop
```

这些命令通过 SSH 管理服务，不需要另开 PC2 相机终端。相机在关闭导航后继续采集，需用 `camera stop` 停止；PC2 重启后不会自动开启。仅看画面的方法和前置依赖见 [相机使用说明](scripts/README.md#相机)。

## 7. 仿真

无需连接机器人。**Gazebo 用于底座导航；MuJoCo 通过关节策略产生真实动力学步态和摆臂。** 默认雷达、定位、建图和导航读取项目配置，二者与实机的差异见 [仿真说明](src/g1_nav/simulation/README.md)。

![普通实验室仿真场景：实验台、通风柜、仪器、推车和行人](docs/images/lab-normal.png)

*普通实验室场景预览。普通场景120㎡，复杂场景384㎡；外观取决于是否安装可选仪器模型。*

MuJoCo 首次使用先安装：

```bash
sudo apt install libglfw3 libgl1 libgomp1
bash scripts/start.sh simulation setup
# 可选：安装两种后端共用的化学仪器外观
bash scripts/start.sh simulation assets
```

**首次使用先建图**，例如MuJoCo普通实验室：

```bash
# 终端一：保持建图运行
bash scripts/start.sh simulation backend:=mujoco scene:=normal task:=mapping gui:=true
# 终端二：短时移动；继续覆盖各区域后停稳保存
bash scripts/start.sh simulation drive 0.20 0 0 5
bash scripts/start.sh simulation save
```

上面的移动仅是操作示例，不代表已覆盖全场。保存成功后退出建图，再用相同后端和场景导航；Gazebo或复杂场景同样先建图，详见[完整步骤](src/g1_nav/simulation/README.md#建图与保存)。已有地图时任选一条：

```bash
# Gazebo：三维窗口 + RViz
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=true
bash scripts/start.sh simulation backend:=gazebo scene:=complex gui:=true

# MuJoCo：关节步态三维窗口 + RViz
bash scripts/start.sh simulation backend:=mujoco scene:=normal gui:=true
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

每次只运行一条；切换前按 **Ctrl+C** 退出。用 RViz 的 **2D Goal Pose** 发目标，或用 `points --simulation` 标点和导航。只看 RViz 时去掉 `gui:=true`，可降低渲染开销。MuJoCo 窗口中 **F** 跟随机器人、**O** 俯瞰；终端的`实时倍率`中，`1.00×`为实时，`0.50×`为半速。内存不足时先关闭其他大内存程序，从普通场景开始。

手动建图、仅测试步态、移动行人、固定目标对照及全部启动选项见 [src/g1_nav/simulation/README.md](src/g1_nav/simulation/README.md)。

### 305真实实验室

按扫描PCD测量重建约22.25 m长的实验室、三扇玻璃双开门、门间观察窗和外侧走廊，保留实际实验台与仪器的摆放；两台移动机器人和确认空地的残点已清理。测量尺寸、局部缺扫补建及实机地图用法见[305说明](maps/305/README.md)。

![305实验室仿真](docs/images/305_lab_overview.webp)

305的MuJoCo观察窗口和RViz目标均为30帧。走廊外侧墙仅在三维窗口中透明，便于观察；雷达与碰撞仍按实体墙处理。实验室分隔墙不透明，门窗保留玻璃材质；F/O切换视角。

```bash
# MuJoCo：关节步态三维窗口 + RViz
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true
# Gazebo：同一布局的底座导航 + RViz
bash scripts/start.sh simulation backend:=gazebo scene:=305 gui:=true
```

305导航每次启动会独立随机决定西、中、东三扇门开启或关闭；门在本轮内保持该状态，可能全部关闭。终端和报告显示具体状态。加 `door_seed:=17` 可复现，`doors:=open` 全开，`doors:=closed` 全关。建图默认全开，切换初始门状态不需重建地图。

305导航默认有两个随机移动的简单障碍：橙色圆柱模拟行人，蓝色矮长方体模拟移动机器人。两者均可在全图可通行区域移动、穿门往返实验室和走廊；可加 `pedestrian_seed:=17` 改变随机去向。布局配置位于[config/scenes/](config/scenes/README.md)，场景代码入口见[仿真说明](src/g1_nav/simulation/README.md#场景源文件)。

每次运行一条，Ctrl+C退出。两引擎共用 `maps/simulation_305/` 的传感器SLAM地图；普通、复杂场景也分别共用 `maps/simulation_normal/` 和 `maps/simulation_complex/`。场景变动后需[重新建图保存](src/g1_nav/simulation/README.md#建图与保存)。

实机305地图位于 `maps/305/map.pcd`、`map.pgm`、`map.yaml`，与仿真地图分开。实机使用前设置 `hardware.yaml` 的 `map_name: "305"`、执行 `config`，启动导航后用2D Pose Estimate给出初始位置。完整步骤见[305说明](maps/305/README.md)。本次没有切换实机当前地图。


## 8. 查看测试报告

实机和仿真结束时按 **Ctrl+C**，等待终端给出报告路径。打开 `logs/evaluation/本次测试目录/report.html`，查看每个目标结果、失败原因、行走距离、速度、轨迹及误差。305仿真还显示实验室净尺寸；仿真用时与现实等待时间分开列出。

```bash
# 重新生成最近一次报告
bash scripts/start.sh report
# 重新生成指定测试报告
bash scripts/start.sh report logs/evaluation/某次测试目录
```

标定点复测会按点名、轮次汇总。实机误差来自定位估计；仿真地图具备独立坐标参考时，还显示真值到达误差。报告解读、人工实测填入方法见 [评价说明](logs/evaluation/README.md)。

## 9. 文件入口与常见问题

| 要做什么 | 去哪里 |
|---|---|
| 改速度、容差、轮廓、规划器、DDS | [config/](config/README.md) |
| 查询完整命令与上层调用 | [scripts/](scripts/README.md) |
| 编译、离线检查 | [构建说明](docs/build.md) |
| 修改实现代码 | [src/](src/README.md) |
| 查看上游驱动与 SDK | [third_party/](third_party/README.md) |
| 查看地图、点位和导出选项 | [maps/](maps/README.md) |
| 调整显示、理解 RViz 状态 | [config/rviz/](config/rviz/README.md) |
| 了解模块关系、算法、恢复策略和评价口径 | [设计原理.md](设计原理.md) |
| 区分测试数据与开发记录 | [logs/](logs/README.md) |

- **改配置后没生效**：执行 `bash scripts/start.sh config`，再重启相应程序；启动检查到生成文件过期时会提示。
- **模型不见或没有路线**：先检查定位和 TF、目标是否已接受，再看终端错误；诊断用话题见 [RViz 说明](config/rviz/README.md)。
- **标定点提示地图变化**：按地图说明备份旧点位并重标，不直接绕过校验。
- **开发复测**：导航或仿真追加 `evaluation_dir:=logs/development`，编译、截图等也放到该目录；日常测试保留在 `logs/evaluation/`。
