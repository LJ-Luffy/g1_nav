# G1 PC2无线导航使用

PC2运行建图和导航，自己的电脑负责操作和显示。以下项目目录均为 `~/g1_nav`，示例无线IP为 **PC2：192.168.1.20，自己电脑：192.168.1.22**，使用时换成现场地址。PC2安装步骤见[部署说明](G1_PC2无线导航部署.md)。

[终端启动](#从自己电脑启动) · [网页导航](#网页导航入口) · [工位动作](#测试手臂) · [结束导航](#结束导航) · [建图](#5-建图和切换地图) · [报告与日志](#7-查看记录)

## 执行命令前

本指南会用到三个环境，按每段标注执行：

| 环境 | 如何进入 | 执行什么 |
|---|---|---|
| 自己的电脑 | 打开本机终端，`cd ~/g1_nav` | wireless、camera、RViz、取回地图和记录 |
| PC2宿主机 | `ssh unitree@PC2无线IP`，然后 `cd ~/g1_nav` | 配网、docker start、docker exec |
| PC2容器 | 在PC2执行 `docker exec -it -w /home/unitree/g1_nav g1-nav bash` | 直接运行项目命令，例如points |

PC2宿主机的 `~/g1_nav` 已绑定到容器的 `/home/unitree/g1_nav`，因此容器生成的地图和日志也在PC2宿主机上。两端的项目目录是各自保存的，需要rsync同步。

常见容器命令的含义：

- `docker start g1-nav`：启动已经安装好的Humble环境，此时不启动建图或导航。
- `docker exec -it -w /home/unitree/g1_nav g1-nav <命令>`：在容器项目目录执行命令，`-it`保留交互终端。
- `-e ROS_LOG_DIR=...`：指定该进程的ROS日志目录；地图仍由map_name决定，评价报告由evaluation_dir决定。

下面需要持续运行的建图、导航命令应保留其终端；停止方式见对应步骤。安装尚未完成时，先按 [部署指南](G1_PC2无线导航部署.md)准备环境。

## 1. 准备自己的电脑（首次使用）

尚无源码时先按[主README](../README.md#1-首次部署)下载项目及子模块；以下假定已有 `~/g1_nav`。在**自己电脑**安装操作工具：`openssh-client`用于SSH登录PC2，`rsync`用于复制地图和日志，`python3-yaml`供脚本读取配置。已安装可跳过。

```bash
sudo apt update
sudo apt install openssh-client rsync python3-yaml
cd ~/g1_nav
```

查看RViz或接收相机数据时，本机还需Ubuntu 22.04和[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。添加好官方软件源后安装：

```bash
sudo apt update
sudo apt install ros-humble-ros-base ros-humble-rviz2 \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-nav2-msgs ros-humble-demo-nodes-cpp ros-humble-rqt-image-view \
  ros-humble-rosbag2 ros-humble-cv-bridge ros-humble-sensor-msgs-py \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-opencv \
  build-essential cmake git fonts-noto-cjk
bash scripts/start.sh build --packages-select g1_description
```

已有上述环境可跳过。只用SSH和点位命令时，本机安装基础操作工具即可。

## 2. 给G1连接Wi-Fi

自己的电脑通过系统网络菜单连接Wi-Fi；G1通过网线登录PC2来配置无线网络。

1. 用网线连接电脑与G1。
2. 在电脑的**设置 → 网络 → 有线 → IPv4**中选择手动，填写地址 `192.168.123.222`、掩码 `255.255.255.0`，网关和DNS留空，保存并重新连接。
3. 在**自己电脑**打开终端登录PC2：

```bash
ssh unitree@192.168.123.164
```

在登录后的 **PC2终端**连接Wi-Fi并查IP：

```bash
nmcli device wifi list ifname wlan0
sudo nmcli --ask device wifi connect "你的Wi-Fi名称" ifname wlan0
ip -br -4 address show dev wlan0
```

按提示输入密码。若显示 `192.168.1.20/24`，PC2无线IP就是 `192.168.1.20`；已经连接时只查IP即可。保留PC2机内的eth0配置。

输入 `exit` 回到自己电脑，通过系统Wi-Fi详情查看本机无线IP，也可以执行：

```bash
ip -br -4 address
ssh unitree@192.168.1.20
```

选择无线网卡的地址，例如 `wlp0s20f3`。无线SSH登录成功后，输入 `exit` 返回，拔掉网线。

在**自己电脑、项目目录**修改地址：

```bash
nano config/wireless.yaml
```

```yaml
pc2: unitree@192.168.1.20
computer_ip: 192.168.1.22
project: /home/unitree/g1_nav
container: g1-nav
```

保存后应用配置：

```bash
bash scripts/start.sh wireless configure
```

该命令统一两端的建图、导航和相机DDS为CycloneDDS，生成 `config/generated/cyclonedds_wireless.xml`，并重新生成PC2运行配置。旧通信配置备份到两端 `logs/development/wireless_config_<时间>/`。不启动建图或导航；PC2容器仅用于生成配置。本机若也要独立运行建图或导航，随后执行 `bash scripts/start.sh config`。

**换Wi-Fi时：**结束导航，按本节接网线给G1连接新Wi-Fi，再查询两端IP、更新配置。地图和点位继续使用。

## 3. 启动导航

机器人先站稳并进入厂家允许行走的状态。以下无线命令、网页、SSH三种启动方式按需选择；已有导航运行时，网页也可直接接入。

### 从自己电脑启动

在**自己电脑终端 A、`~/g1_nav`**执行。

```bash
bash scripts/start.sh wireless start enable_motion:=true
```

这会通过 SSH 启动 PC2 导航，收到目标后机器人会行走。导航进程在 PC2 容器内运行，默认关闭相机和 PC2 端 RViz。两端保存本轮记录，终端 A 保持连接。

只检查雷达、定位和规划时，用下面的命令启动。默认 `enable_motion:=false`。

```bash
bash scripts/start.sh wireless start
```

#### 可选：打开RViz

在**自己电脑终端B、项目目录**执行：

```bash
bash scripts/start.sh wireless view
```

显示地图、机器人、路径和代价图。同位置重启时会尝试恢复并验证上次定位；搬动后或恢复失败时，用 **2D Pose Estimate** 校正初始定位，用 **2D Goal Pose** 指定目标位置和朝向。RViz仅负责显示和交互，标定点命令可独立使用。在终端B按 **Ctrl+C** 可独立关闭查看窗口，无需先停止导航；通常立即退出，清理卡住时最多等待3秒，再按一次可立即结束。加 `--camera` 时还会关闭本机相机转发，清理最多再等待3秒。关闭查看窗口后，机器人上已启动的导航继续运行。

### 网页导航入口

完成无线配置后，在 **PC2 宿主机终端**执行：

```bash
docker start g1-nav
docker exec -it -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh web --host 192.168.1.20
```

保持 PC2 终端运行，在**自己的电脑浏览器**打开 `http://192.168.1.20:8080`。若网页服务已经启动，重复执行命令会显示已有网址。

1. 已有导航时直接接入。开启新一轮时，机器人进入可行走的状态后，在导航控制页下方的「地图与设置」选好地图，点「启动导航」。发送目标后机器人即可行走。
2. 需要校正定位时，在地图上选机器人实际位置、拖出朝向，展开「设置机器人位置」提交。等待定位匹配。
3. 在地图上选目标并拖出朝向，点「预览路线」查看规划，再点「开始导航」执行。「保存选点」只保存标定点。
4. 做工位测试时，使用原厂常规运控。在「工位动作测试」选动作，点「开始测试」启动独立 demo。可与导航同时运行。点「停止测试」收臂，动作结束后点「查看动作报告」。
5. 点「结束导航 · 保存报告」后，浏览器自动下载包含本轮导航和全部手臂报告的 ZIP。原始记录仍保存在 PC2。详见 [结束导航](#结束导航)。

需要 RViz 时，在**自己的电脑、项目根目录**另开终端执行：

```bash
bash scripts/start.sh wireless view
```

RViz 终端按 Ctrl+C 关闭显示，PC2 导航继续运行。

### 通过SSH在PC2启动

在**自己电脑**登录PC2，然后执行：

```bash
ssh unitree@192.168.1.20
# 登录PC2后执行
cd ~/g1_nav
docker start g1-nav
mkdir -p logs/wireless/ssh
docker exec -it -e ROS_LOG_DIR=/home/unitree/g1_nav/logs/wireless/ssh/ros \
  -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh navigation enable_motion:=true rviz:=false camera:=false \
  evaluation:=true evaluation_dir:=logs/wireless/ssh
```

同样允许机器人执行导航，终端保持运行。本方式的报告保存在PC2 `logs/wireless/ssh/`，结束后按[第7节](#7-查看记录)取回。

需要显示时，在**自己电脑的另一终端、项目目录**执行：

```bash
source scripts/env.sh navigation
rviz2 -d config/rviz/navigation.rviz
```

### 测试手臂

使用 G1 原厂常规运控（FSM 500/501），选择留有伸臂空间的位置。可在网页「工位动作测试」启动独立 demo，支持与导航并行，或在**自己的电脑另开终端**进入 PC2 的 `g1-nav` 容器。

```bash
ssh -t unitree@192.168.1.20 \
  'docker exec -it -w /home/unitree/g1_nav g1-nav bash'
```

在**容器内、`/home/unitree/g1_nav`**执行，下面的动作任选一条。

```bash
bash scripts/start.sh arm-demo run single_reach   # 右臂前伸
# bash scripts/start.sh arm-demo run dual_reach   # 双臂前伸
# bash scripts/start.sh arm-demo run wrist_sweep  # 右腕前伸后横移
# bash scripts/start.sh arm-demo run tube_transfer  # 试管取放演练
# bash scripts/start.sh arm-demo run dual_grasp  # 双臂夹抱取放
# bash scripts/start.sh arm-demo run hand_over   # 双手交接
# bash scripts/start.sh arm-demo run pipette     # 移液点样
```

另开一个容器终端可查看动作状态。

```bash
bash scripts/start.sh arm-demo status
```

提前结束时，在动作终端按 **Ctrl+C**，或在另一容器终端执行下面的命令。机器人收臂、短暂停稳并交还上肢控制后，同一轮导航可继续使用。

```bash
bash scripts/start.sh arm-demo stop
```

测试期间保持起始腰姿，动作报告可查看腰部最大偏离。工位演练用空手完成，取放点随站位和台面高度设置。双臂、腰部增益和动作设置在下次启动 demo 时生效。[PC2 参数文件](../config/arms.yaml) · [动作与站位说明](../src/g1_nav/arms/README.md)

### 结束导航

网页操作时，点「结束导航 · 保存报告」。报告生成后自动下载 `g1_report_<会话ID>.zip`，包含本轮导航和所有手臂动作的原始报告与采样文件，保存到浏览器默认下载目录。可点「下载整轮报告」再次下载；等电脑收到报告后再关闭机器人。关闭浏览器标签页后，当前导航继续运行。退出网页服务用 PC2 的启动终端 **Ctrl+C**。

命令启动时，在启动导航的终端按 **Ctrl+C**，等待退出和报告生成。无线断开或关闭RViz不等于取消目标，PC2可能继续执行；需要停止导航时使用其启动终端。用 `wireless start` 启动时会自动取回记录，看到“两端记录已保留”后即可关机。关闭RViz只关闭显示；紧急停车使用现场遥控器。

## 4. 保存和执行标定点

以下命令在 **PC2容器终端**执行。先从自己电脑另开终端登录并进入容器：

```bash
ssh unitree@192.168.1.20
docker exec -it -w /home/unitree/g1_nav g1-nav bash
```

### 保存点位

导航和定位保持运行，确认没有活动导航目标后，用遥控器把机器人带到实验站位，停稳后保存位置和朝向：

```bash
bash scripts/start.sh points capture bench_a
```

`bench_a`是自定义点名，只保存，不执行导航；覆盖同名点加 `--replace`。

已知地图坐标时也可直接保存，例如X为2.30米、Y为-1.10米、朝向90度：

```bash
bash scripts/start.sh points set bench_b 2.30 -1.10 90
```

点位保存在PC2 `maps/当前地图/stations.yaml`，与当前地图绑定。

### 查看和执行

```bash
bash scripts/start.sh points list
bash scripts/start.sh points go bench_a
```

`go`会让机器人行走，需要主导航以 `enable_motion:=true`运行。输出“已到达：bench_a”表示成功；停住或显示WAITING不代表到达。执行终端按Ctrl+C可取消任务。

两个点依次执行10轮，每次到达后停留2秒：

```bash
bash scripts/start.sh points go bench_a bench_b --repeat 10 --pause 2
```

需要把点位复制到**自己电脑**时，本机应已有PC2同一次导出的地图文件；尚未同步时先按[第5节](#5-建图和切换地图)取回地图。然后在本机项目目录执行：

```bash
rsync -av unitree@192.168.1.20:~/g1_nav/maps/room_01/stations.yaml maps/room_01/
```

将 `room_01`换成当前地图名。

## 5. 建图和切换地图

### 选择地图、启动建图

先结束导航。在 **PC2终端**设置新地图名，例如 `lab_305_new`：

```bash
cd ~/g1_nav
nano config/hardware.yaml
```

修改 `map_name: lab_305_new`，然后执行：

```bash
# 在PC2宿主机、~/g1_nav执行；这是建图终端A
# 1. 启动已有Humble容器
docker start g1-nav
# 2. 按刚设置的map_name生成参数
docker exec -it -w /home/unitree/g1_nav g1-nav bash scripts/start.sh config
# 3. 准备PC2建图日志目录
mkdir -p logs/wireless/mapping
# 4. 启动雷达、FAST-LIO和RTAB-Map；保留终端A
docker exec -it -e ROS_LOG_DIR=/home/unitree/g1_nav/logs/wireless/mapping/ros \
  -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh mapping rviz:=false sigterm_timeout:=60
```

前两步只准备软件环境和参数，第4步才开始采集雷达并建图。`rviz:=false`让PC2不打开显示窗口，`sigterm_timeout:=60`为退出时留出数据库收尾时间。

建图程序不发送行走速度；用厂家遥控器带机器人缓慢覆盖房间和过道，再返回扫描过的区域形成回环。终端A保持运行，试建新地图使用新名称。

需要实时看图时，在**自己电脑、项目目录**执行：

```bash
bash scripts/start.sh wireless view --mapping
```

该命令只打开建图RViz，不启动PC2建图、不驱动机器人，也不要求先运行 `wireless start`；Ctrl+C关闭显示。两端须已执行无线配置，ROS域保持一致，本机须已编译 `g1_description` 模型包（见第1节）。显示日志保存在本机 `logs/wireless/mapping_view_本轮时间_后缀/computer/`。

若机器人和地图都不显示，先确认PC2建图终端仍在运行，然后在**自己电脑、项目目录**检查：

```bash
source scripts/env.sh navigation
printenv RMW_IMPLEMENTATION ROS_DOMAIN_ID CYCLONEDDS_URI
ros2 topic echo /robot_description --once --no-daemon --qos-durability transient_local --field data
ros2 topic echo /rtabmap/map --once --no-daemon --qos-durability transient_local --field info
```

应使用 `rmw_cyclonedds_cpp`、与PC2相同的域（默认42）和 `file:///项目绝对路径/config/generated/cyclonedds_wireless.xml`。等待无输出时按Ctrl+C；两端IP变更后重新执行 `wireless configure` 并重启建图和RViz。能收到模型但没有地图时，还需检查PC2建图终端的里程计和RTAB-Map报错。地图话题为 `/rtabmap/map`，固定坐标系为 `map`；普通导航的 `/map` 不用于实时建图显示。

### 保存地图并复制到自己电脑

机器人停稳后，保持终端A的建图运行。另开SSH登录PC2，在**PC2宿主机终端B、`~/g1_nav`**保存：

```bash
cd ~/g1_nav
docker exec -it -w /home/unitree/g1_nav g1-nav bash scripts/start.sh save
```

看到“导出完成”后，回到终端A按一次Ctrl+C，等待数据库保存、进程完全退出，再复制地图。PC2的 `maps/lab_305_new/` 中包含：`map.db`建图数据库、`map.pcd`定位点云、`map.pgm`二维图和 `map.yaml`地图配置。

在**自己电脑、项目目录**取回地图和建图记录：

```bash
mkdir -p maps/lab_305_new logs/wireless/mapping
rsync -av unitree@192.168.1.20:~/g1_nav/maps/lab_305_new/ maps/lab_305_new/
rsync -av unitree@192.168.1.20:~/g1_nav/logs/wireless/mapping/ logs/wireless/mapping/
xdg-open maps/lab_305_new/map.pgm
```

两端保留同一次导出的地图文件，RViz显示PC2发布的地图。同步完成后核对 `map.pcd`、`map.pgm`、`map.yaml`，保留原始数据库；不要用另一张地图的同名文件补配。

使用新地图或切回 `305`、`room_01`时，在PC2修改 `map_name`、执行 `config`，再启动导航。重新建图后重新保存标定点。地图重导等操作见[地图说明](../maps/README.md#保存与重新导出)。

## 6. 相机数据

相机默认关闭。需要时在**自己电脑、项目目录**启动，首次准备见[相机部署](G1_PC2无线导航部署.md#7-可选相机准备)：

```bash
bash scripts/start.sh camera start
bash scripts/start.sh camera status
```

查看导航画面中的彩色图，使用 `bash scripts/start.sh wireless view --camera`。相机独立运行，使用结束执行 `bash scripts/start.sh camera stop`。

### 开启需要的数据流

修改本机 `config/camera.yaml`，保存后执行 `bash scripts/start.sh camera restart`：

| 开关 | 数据 |
|---|---|
| `enable_depth: true` | 原始深度图 |
| `align_depth: true` | 对齐彩色的深度图，需开启depth |
| `enable_pointcloud: true` | 深度点云，需开启depth |
| `enable_infra1: true` / `enable_infra2: true` | 左/右红外图 |
| `enable_gyro: true` / `enable_accel: true` | 相机陀螺仪/加速度计 |

相机数据可供程序订阅；当前导航使用雷达，开启图像或深度采集不会自动将其融合进导航。

### 读取和录制

在**自己电脑的新终端、项目目录**加载相机环境：

```bash
source scripts/env.sh camera
ros2 topic list -t
```

| 数据 | 话题 | 类型（sensor_msgs/msg） |
|---|---|---|
| 彩色 | `/camera/color/image_raw` | Image |
| 原始深度 | `/camera/depth/image_rect_raw` | Image |
| 对齐深度 | `/camera/aligned_depth_to_color/image_raw` | Image |
| 左/右红外 | `/camera/infra1/image_rect_raw`、`/camera/infra2/image_rect_raw` | Image |
| 彩色/深度内参 | `/camera/color/camera_info`、`/camera/depth/camera_info` | CameraInfo |
| 对齐深度内参 | `/camera/aligned_depth_to_color/camera_info` | CameraInfo |
| 点云 | `/camera/depth/color/points` | PointCloud2 |
| 陀螺仪/加速度计 | `/camera/gyro/sample`、`/camera/accel/sample` | Imu |

话题以实际开启的数据流为准；坐标变换在 `/tf`、`/tf_static`。查看图像、内参和IMU：

```bash
ros2 run rqt_image_view rqt_image_view
ros2 topic echo /camera/color/camera_info --once --qos-reliability best_effort
ros2 topic echo /camera/gyro/sample --once --qos-reliability best_effort
```

在图像窗口选择彩色、深度或红外话题。程序订阅上表话题即可获取数据，使用Sensor Data QoS；深度换算按消息编码和驱动深度单位，空间计算结合对应内参和TF。

录制需要的数据，例如彩色、深度及内参：

```bash
ros2 bag record -o "logs/wireless/camera_$(date +%Y-%m-%d_%H-%M-%S)" \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_rect_raw /camera/depth/camera_info /tf /tf_static
```

Ctrl+C结束。bag保存在执行录制的电脑上；导航记录默认只保存导航数据。

## 7. 查看记录

从网页启动的导航原始记录保存在 PC2 项目的 `logs/evaluation/`；结束导航后，导航和手臂报告打包下载到电脑的浏览器下载目录。导航报告点「查看本次报告」，工位动作完成后点「查看动作报告」。

用 `wireless start` 启动时，结束后会取回记录并打印本机 `report.html` 路径。导航和工位动作报告都在 `logs/wireless/<本轮目录>/pc2/evaluation/`，控制台和 ROS 日志在该会话的 `pc2/diagnostics.tar.gz`。[无线会话记录](../logs/wireless/README.md)

记录没有取回时，在**自己电脑、项目目录**补取：

```bash
bash scripts/start.sh wireless fetch
```

通过SSH直接启动的导航，在退出后回到**自己电脑、项目目录**复制报告：

```bash
mkdir -p logs/wireless/ssh
rsync -av unitree@192.168.1.20:~/g1_nav/logs/wireless/ssh/ logs/wireless/ssh/
```

建图记录见第5节，相机录制见第6节。无线SSH能连但ROS画面没有数据时，先核对两端IP并重新 `wireless configure`，再打开RViz；Wi-Fi需允许设备互访。
