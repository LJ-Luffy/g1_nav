# G1 建图与导航

面向宇树 **G1 29DOF + MID360S** 的 ROS 2 项目，提供雷达建图、地图定位、定点导航与动态避障，也支持地图标定点、D435i 画面、导航评价及 MuJoCo 仿真。

## 先选择运行方式

| 方式 | 导航运行在哪里 | 从哪里开始 |
|---|---|---|
| 外接电脑有线连接 G1 | 自己的 Ubuntu 22.04 + ROS 2 Humble 电脑 | 按本文第1～6节操作 |
| PC2 机载运行，无线操作 | G1 PC2 的 Humble 容器；自己的电脑负责操作和可选显示 | 首次看 [PC2部署](docs/G1_PC2无线导航部署.md)，日常看 [PC2使用](docs/G1_PC2用户使用.md) |
| 仿真 | 自己的 Ubuntu 22.04 + ROS 2 Humble 电脑 | 完成编译后看 [第7节](#7-仿真)，无需连接机器人 |

**本文命令默认在自己的导航电脑、`~/g1_nav` 目录执行。** 新终端先执行 `cd ~/g1_nav`；`scripts/start.sh` 自动加载 ROS 和当前项目的工作空间。PC2 命令按无线指南执行，注意区分宿主机、容器和自己的电脑。

[首次部署](#1-首次部署) · [配置](#2-连接与配置) · [建图](#3-建图与保存) · [导航](#4-实机导航) · [标定点](#5-保存和使用标定点) · [相机](#6-相机) · [仿真](#7-仿真) · [报告](#8-查看测试报告) · [网页](#网页操作)

## 1. 首次部署

已部署的电脑可从第2节开始。首次先按 [ROS官方说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 **Humble Desktop**，再下载项目并安装系统依赖：

```bash
git clone --recurse-submodules https://github.com/LJ-Luffy/g1_nav.git ~/g1_nav
cd ~/g1_nav
sudo apt update
sudo apt install build-essential cmake git libssl-dev libapr1-dev libeigen3-dev libpcl-dev \
  python3-dev python3-pip python3-setuptools python3-wheel python3-venv \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  python3-opencv python3-matplotlib nlohmann-json3-dev fonts-noto-cjk \
  ros-humble-ament-cmake-python ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rtabmap-ros \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-robot-state-publisher \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2 ros-humble-rviz-default-plugins \
  ros-humble-ament-cmake-gtest
```

已有源码时，用 `git submodule update --init --recursive` 补齐上游依赖。接着按 [SDK安装说明](docs/build.md#首次编译前安装-sdk) 安装 Livox-SDK2、原生 Cyclone DDS 和宇树 Python SDK。

SDK 装好后，在项目根目录执行：

```bash
bash scripts/start.sh build
bash scripts/start.sh config
```

`build` 编译项目，`config` 根据配置生成运行参数；两者不会驱动机器人。构建缓存位于 `~/.cache/g1_nav/workspaces/`，编译日志位于 `logs/development/colcon/`。完整说明见 [构建文档](docs/build.md)。

## 2. 连接与配置

用网线连接电脑与 G1，在系统网络设置中将电脑有线地址设到机器人网段，例如 `192.168.123.222/24`。用 `ip -br address` 查看网卡名，再编辑 [config/hardware.yaml](config/hardware.yaml)：

| 设置 | 填写内容 |
|---|---|
| `network_interface` / `host_ip` / `lidar_ip` | 电脑有线网卡 / 电脑有线 IP / 雷达 IP |
| `map_name` | 读取或保存 `maps/<map_name>/`；新场地使用新名字，例如 `lab_01` |
| `robot_length` / `robot_width` | 二维规划名义框的总长、总宽，单位米；携物时需核对实际占用 |
| `max_forward_speed` / `max_yaw_speed` | 前进上限（m/s）/ 转向上限（rad/s） |
| `navigation.xy_goal_tolerance` / `yaw_goal_tolerance` | 到达位置容差（米）/ 朝向容差（弧度） |
| `hardware_verified` | 核对网络、安装外参和尺寸后设为 `true`；`false` 会阻止实机建图和导航启动 |

修改后执行，再重启相应程序：

```bash
bash scripts/start.sh config
```

配置文件不会修改系统网卡地址。日常修改 `hardware.yaml`，不要直接改 `config/generated/`；生成文件缺失或过期时，启动会要求重新生成。

DDS 默认使用 CycloneDDS。全局/局部规划器的选择及关键参数在hardware的navigation内，说明见 [规划器参数](config/README.md#规划器选择)；相机和无线地址见 [配置说明](config/README.md)；更换机器人型号或雷达安装方式时，核对 [机器人型号](config/robot_models.yaml) 和 [安装外参](设计原理.md#雷达安装外参的来源)。

## 3. 建图与保存

**前置条件：**已完成连接、编译和配置；先结束导航。新场地先修改 `map_name` 并执行 `config`，同名导出会替换原地图。

```bash
# 终端一：启动雷达、里程计和建图，保持运行
bash scripts/start.sh mapping sigterm_timeout:=60
```

建图程序不发送行走速度。用遥控器带机器人缓慢覆盖房间和过道，并返回扫描过的区域形成回环。`sigterm_timeout:=60` 为退出时留出数据库收尾时间。

扫完后让机器人停稳，保持终端一运行，在**同一台电脑的终端二**保存：

```bash
cd ~/g1_nav
bash scripts/start.sh save
```

看到“导出完成”后，回到终端一按 **Ctrl+C**，等待数据库写入和进程退出。输出在 `maps/<map_name>/`：

| 文件 | 用途 |
|---|---|
| `map.pcd` | 三维地图，供定位 |
| `map.pgm` + `map.yaml` | 二维地图，供规划 |
| `map.db` | 建图原始记录，供重新导出 |

已有数据库只需重导二维图时，**先退出建图**，再运行 `bash scripts/start.sh save --offline`。地图切换、导出选项和点位失效规则见 [地图说明](maps/README.md)。

PC2 机载建图的容器启动、地图保存及两端同步见 [无线建图步骤](docs/G1_PC2用户使用.md#5-建图和切换地图)；自己的电脑用 `bash scripts/start.sh wireless view --mapping` 查看实时地图。

## 4. 实机导航

**前置条件：**当前地图已有同一次导出的 PCD、PGM 和 YAML；同一时间只运行一个导航程序。先用以下命令检查定位、地图和规划：

```bash
bash scripts/start.sh navigation
```

默认不发送实机运动速度。检查完成后按 Ctrl+C 退出；机器人站稳、吊带解开、附件收好，并用遥控器进入允许行走的状态后，再启动运动模式：

```bash
bash scripts/start.sh navigation enable_motion:=true
```

项目检查已有运控模式，不替机器人切换模式。打开 RViz 后：

1. 核对机器人在地图中的位置和朝向；不正确时，用 **2D Pose Estimate** 指定实际位置与朝向。
2. 用 **2D Goal Pose** 拖出目标位置和最终朝向，松开后提交任务；运动模式下机器人会行走。
3. 只有绿色 **ARRIVED** 表示到达；**WAITING / RECOVERING** 表示仍在等待或脱困，停住不等于完成。

同位置重启会尝试恢复上次可靠定位，并用当前雷达重新验证。搬动较远或恢复失败时仍需提供初始位置。有效定位下，标定点导航可不打开 RViz。

| 常用启动参数 | 效果 |
|---|---|
| `camera:=false` | 跳过 PC2 相机服务的自动启动 |
| `rviz:=false` | 不开 RViz，也不自动启动 PC2 相机服务 |
| `evaluation:=false` | 不记录本轮评价 |

结束时在**启动导航的终端**按 **Ctrl+C**，等待报告生成后再关闭终端。已经运行的 PC2 相机需单独停止。界面工具见 [RViz说明](config/rviz/README.md)，定位与到达机制见 [设计原理](设计原理.md)。

## 5. 保存和使用标定点

标定点保存地图中的“位置 + 朝向”，例如实验台 `bench_a`、出发点 `home`。**保存点位不会让机器人移动；`go` 才发送导航目标。**

先启动对应地图的导航，在同一台导航电脑另开终端：

```bash
cd ~/g1_nav
# 机器人停稳在出发点，保存当前定位位置和朝向
bash scripts/start.sh points capture home
# 等待在 RViz 用 Mark Station 工具拖出实验台前的位置和朝向
bash scripts/start.sh points teach bench_a
# 查看点位
bash scripts/start.sh points list
# 导航到实验台；成功后停在那里
bash scripts/start.sh points go bench_a
# 需要返回时另发任务
bash scripts/start.sh points go home
```

`capture` 保存机器人当前站位，`teach` 保存地图上选择的站位。选点应位于可站立的空地。实机移动需要主导航以 `enable_motion:=true` 启动；PC2 模式下在 PC2 容器内执行点位命令，见 [无线标定点步骤](docs/G1_PC2用户使用.md#4-保存和执行标定点)。

| 其他操作 | 命令 |
|---|---|
| 输入 x=1.2 m、y=2.0 m、朝向90° | `bash scripts/start.sh points set bench_a 1.2 2.0 90` |
| 覆盖同名点 | 在 `capture`、`teach` 或 `set` 末尾加 `--replace` |
| 往返3轮，共6个目标 | `bash scripts/start.sh points go bench_a home --repeat 3` |
| 每点成功后停5秒 | 在 `go` 末尾加 `--pause 5`；默认2秒 |
| 仿真中使用点位 | `bash scripts/start.sh points --simulation go bench_a`；其他子命令同样加 `--simulation` |

顺序任务按 **bench_a → home** 重复执行，每点成功后才发下一点，失败停止；Ctrl+C 取消本序列自己的目标。点位保存在 `maps/<map_name>/stations.yaml`，重建或修改地图后需备份旧点位并重新标定，见 [地图绑定规则](maps/README.md#标定点与地图绑定)。

上层实验程序可调用 `points go bench_a`，等待成功后再操作仪器。成功返回0、任务失败返回1、中断返回130；示例见 [上层程序调用](scripts/README.md#上层程序调用)。

## 6. 相机

D435i 通过 USB 接 PC2。PC2 宿主机需已具备可正常采集的 Foxy、RealSense SDK 和 ROS 驱动；`camera setup` 只配置服务。先核对 [camera.yaml](config/camera.yaml) 的 PC2 地址、相机工作空间、话题及本机接收地址，前置检查见 [相机配置](config/README.md#相机配置)。

在**自己的电脑、项目根目录**执行：

```bash
bash scripts/start.sh camera setup    # 首次配置 SSH 密钥和 PC2 服务，按提示输入密码
bash scripts/start.sh camera start    # 启动采集并等待实际图像
bash scripts/start.sh camera status   # 查看状态
bash scripts/start.sh camera logs     # 查看采集日志
bash scripts/start.sh camera restart  # 修改采集配置后同步并重启
bash scripts/start.sh camera stop     # 结束使用后停止采集
```

相机用于观察和取数。导航默认随 RViz 自动请求启动服务；关闭导航后 PC2 继续采集，重启 PC2 后不会自动采集。单独看图见 [相机命令](scripts/README.md#相机)，深度、红外、内参、点云及 IMU 读取见 [相机数据](docs/G1_PC2用户使用.md#6-相机数据)。

## 7. 仿真

MuJoCo 在本机的独立通信域运行，速度指令只驱动仿真模型。随仓库保存的三张仿真地图经过场景几何约束校准，用于减少建图偏差对导航评价的影响。地图来源与使用范围见 [仿真说明](src/g1_nav/simulation/README.md#地图来源与精度边界)。

首次在自己的电脑、项目根目录安装依赖和策略。305 详细场景还需运行 `simulation assets`。

```bash
sudo apt install libglfw3 libgl1 libgomp1
bash scripts/start.sh simulation setup
bash scripts/start.sh simulation assets
```

完成 setup 后，任选一个场景启动。

```bash
bash scripts/start.sh simulation scene:=normal gui:=true
bash scripts/start.sh simulation scene:=complex gui:=true
bash scripts/start.sh simulation scene:=305 gui:=true
```

| 场景 | 内容 | 地图目录 |
|---|---|---|
| `normal` | 普通实验室，12×10 m | `maps/simulation_normal/` |
| `complex` | 复杂实验室，24×16 m | `maps/simulation_complex/` |
| `305` | 按扫描重建的实验室、玻璃门窗与走廊 | `maps/simulation_305/` |

![普通实验室仿真布局](docs/images/lab-normal.png)

*项目仿真截图；仪器外观取决于所装资产，来源见[图片说明](docs/images/README.md)。*

等待定位和导航激活后，用 RViz 的 **2D Goal Pose** 发目标，或用 `points --simulation` 保存、执行点位。每次只开一套，切换前按 **Ctrl+C** 退出并等待报告。去掉 `gui:=true` 只开 RViz；加 `rviz:=false` 可关闭 RViz。MuJoCo 窗口中 **F** 跟随、**O** 俯瞰；终端实时倍率 `0.50×` 表示仿真1秒需要现实2秒。

### 建图或更新仿真地图

缺少地图、校验不匹配或修改了静态布局时，先建图。以下以 MuJoCo 普通场景为例：

```bash
# 终端一：保持建图运行
bash scripts/start.sh simulation scene:=normal task:=mapping gui:=true
# 终端二：短时手动移动，依次为前向、横向、转向速度及秒数
bash scripts/start.sh simulation drive 0.20 0 0 5
# 继续覆盖各区域并补扫，停稳后保存
bash scripts/start.sh simulation save
```

建图时先确认前方空间，再手动移动并覆盖各区域。保存成功后按 Ctrl+C 退出建图，再启动相同场景的导航。完整建图、仅步态、移动障碍和固定目标对照见 [仿真操作](src/g1_nav/simulation/README.md)。

`simulation save` 得到原始SLAM导出图，不会自动应用随仓库地图的几何校准。地图更新后需重新标定点位。

### 305真实实验室

![305实验室后排实验台与墙体](docs/images/305_current_layout.webp)

*共用场景的 MuJoCo 渲染；扫描依据、补建范围和素材来源见[305说明](maps/305/README.md)。*

305导航启动时随机决定三扇门的开闭，本轮内保持不变，可能全部关闭。可追加 `doors:=open` 全开、`doors:=closed` 全关或 `door_seed:=17` 复现。默认另有模拟行人和移动机器人的两个动态障碍；`pedestrian_seed:=17` 控制随机去向。门状态、行人选项及显示说明见 [305仿真操作](src/g1_nav/simulation/README.md#305实测布局实验室)。

实机305地图另存于 `maps/305/`，与仿真地图坐标不同。实机使用时需在 hardware 中选择 `map_name: 305`、执行 `config` 并核对初始定位，完整步骤见 [实机305导航](maps/305/README.md#实机305导航)。

## 8. 查看测试报告

在启动终端按 **Ctrl+C** 结束导航，等终端给出路径后打开 `report.html`。目标表分别显示位置误差（厘米）和朝向误差（度），按最右列的“展开”可查看该目标的明细。下方轨迹图标出起点、终点和各编号目标。目标数据在 `goals.csv`，过程采样在 `trace.csv`，无线启动结束后压缩为 `trace.csv.gz`。

| 启动方式 | 默认保存位置 |
|---|---|
| 本机实机导航、仿真 | `logs/evaluation/<本轮目录>/` |
| `wireless start` | 两端 `logs/wireless/<本轮目录>/`，报告在 `pc2/evaluation/` 下 |
| 开发复测 | 显式追加 `evaluation_dir:=logs/development` |

```bash
bash scripts/start.sh report                              # 重生成最近一次日常测试报告
bash scripts/start.sh report logs/evaluation/某次测试目录   # 重生成指定报告
```

仿真报告同时列出现实用时、仿真用时和实时倍率，`1.00×` 表示二者同步。位置和朝向误差各自标明是仿真真值、定位估计还是独立实测。解释和实测补填方法见[评价说明](logs/evaluation/README.md)。

## 网页操作

终端、RViz 和无线启动步骤继续适用。网页是新增的导航入口，可查看地图和轨迹、选点导航、保存点位、设置初始位置、调整常用参数及查看报告。

**本机仿真**先完成第7节依赖安装，在自己的电脑、项目根目录执行。

```bash
cd ~/g1_nav
bash scripts/start.sh web --simulation
```

浏览器打开 `http://127.0.0.1:8080`，点击「启动仿真」。默认普通场景、动态行人开启、桌面窗口关闭，场景和窗口在「地图与设置」选择。网页只控制虚拟 G1。

**PC2 实机**先完成[无线部署](docs/G1_PC2无线导航部署.md)及建图，在 PC2 宿主机终端执行，示例 IP 换成 PC2 的 Wi-Fi 地址。

```bash
docker start g1-nav
docker exec -it -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh web --host 192.168.1.20
```

自己的电脑打开 `http://192.168.1.20:8080`。可连接已运行的导航，也可从页面启动。默认拟运行，勾选「允许实机行走」后启动的导航可驱动机器人。需要初始定位时，选中实际位置和朝向，展开「设置机器人位置」提交，再等待定位匹配。

在地图拖出目标朝向，点「开始导航」执行。「保存选点」只保存点位。「结束导航 · 保存报告」结束整轮并显示报告链接。网页启动的报告默认保存在服务所在电脑的 `logs/evaluation/`。网页服务用它的终端 `Ctrl+C` 退出，关闭浏览器标签页后导航继续运行。完整操作、原有会话接入及开发目录设置见[网页说明](src/g1_nav/web/README.md)。

## 9. 文件入口与常见问题

| 要做什么 | 去哪里 |
|---|---|
| 改速度、容差、轮廓、规划器、DDS | [配置说明](config/README.md) |
| 查完整命令及上层调用示例 | [操作脚本](scripts/README.md) |
| 查编译、离线检查 | [构建说明](docs/build.md) |
| 找实现模块及上游依赖 | [源码索引](src/README.md)、[上游依赖](third_party/README.md) |
| 查地图、点位、导出选项 | [地图说明](maps/README.md) |
| 查 RViz 显示和状态 | [RViz说明](config/rviz/README.md) |
| 了解算法、参数依据、恢复和评价口径 | [设计原理](设计原理.md) |
| 区分日常、无线和开发记录 | [日志说明](logs/README.md) |

- **改配置后没生效**：执行 `config`，再重启程序；不要手改生成文件或摘要。
- **模型不见或没有路线**：先核对定位、TF、目标是否已接受和终端报错，再按 [RViz说明](config/rviz/README.md) 诊断。
- **提示标定点地图变化**：备份旧点位并重标，步骤见 [地图绑定](maps/README.md#标定点与地图绑定)。
- **开发记录放哪里**：编译、回归、截图、地图重建及临时备份统一放 `logs/development/`；直接调用评价脚本使用 `--output-dir logs/development`，保留用户原始测试数据。
