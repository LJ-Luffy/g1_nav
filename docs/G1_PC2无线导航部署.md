# 把无线导航部署到G1 PC2

本说明用于在原厂G1 PC2上安装建图、导航及无线操作环境。完成后交给操作人员按[用户使用说明](G1_PC2用户使用.md)进行建图、点位导航和数据采集。文中项目目录为 `~/g1_nav`。

## 1. 先明确两台电脑的分工

| 设备 | 安装什么、做什么 |
|---|---|
| G1 PC2 | 本项目实机代码、G1模型、305/room_01地图；运行雷达、定位、导航、SDK速度接口和评价记录 |
| 自己的电脑 | 通过SSH启动任务、发目标并取回记录；需要RViz显示或本机处理相机数据时，再安装Humble及对应依赖 |

PC2保留原厂系统。Docker只是提供Humble需要的Ubuntu22.04软件环境：安装一次镜像，创建一个叫 `g1-nav` 的容器，日常启动这个容器即可。地图、配置、日志仍在PC2的项目目录中。

本项目PC2的参考部署配置如下，其他设备先核对实际网卡和地址：Ubuntu **20.04.6 / aarch64**，8个逻辑CPU、约15GiB内存、1.9TB磁盘，Docker24.0.7。机内 `eth0=192.168.123.164`，雷达 `192.168.123.120`。这些机内地址保留；无线地址另查。

已有 `g1-nav` 镜像、容器和编译结果时，从第5节核对配置、第6节检查运行开始。`docker start`只启动软件环境，`docker exec`才在容器中运行具体命令；终端与目录约定见[用户指南](G1_PC2用户使用.md#执行命令前)。

## 2. 接网线给PC2配置Wi-Fi

自己的电脑先通过系统网络菜单连接实验用Wi-Fi。PC2的无线网络从有线SSH终端配置：

1. 用网线连接电脑与G1。
2. 在自己电脑的“设置 → 网络 → 有线 → IPv4”选择手动，设置地址 `192.168.123.222`、掩码 `255.255.255.0`，网关/DNS留空，重新连接有线网络。
3. **自己电脑执行**下面的SSH命令：

```bash
ssh unitree@192.168.123.164
```

登录后显示 `unitree@ubuntu`。以下在 **PC2** 执行，连接与自己电脑相同的Wi-Fi：

```bash
sudo nmcli radio wifi on
nmcli device wifi list ifname wlan0
sudo nmcli --ask device wifi connect "你的Wi-Fi名称" ifname wlan0
ip -br -4 address show dev wlan0
```

sudo提示时输入PC2用户密码；Wi-Fi提示时输入网络密码。网卡名以 `nmcli device status` 为准。已连好所需Wi-Fi时只查IP，不必重连。输出 `192.168.1.20/24`代表无线IP为 `192.168.1.20`。

自己的电脑在Wi-Fi详情中查看无线IPv4，或执行 `ip -br -4 address`读取无线网卡地址。下文以PC2 `192.168.1.20`、自己电脑 `192.168.1.22`为例，以现场结果为准。

从有线SSH终端 `exit`退出，再在自己电脑测试无线登录：

```bash
ssh unitree@192.168.1.20
```

确认成功后才拔网线。更换Wi-Fi时重复上述步骤；安装后还需按第5节更新无线消息配置。完整换网操作已合并在[用户说明第2节](G1_PC2用户使用.md#2-给g1连接wi-fi)。

## 3. 复制实机项目和两张地图

**PC2终端执行一次：**

```bash
mkdir -p ~/g1_nav
```

**自己的电脑另开终端，在完整项目根目录执行：**

```bash
cd ~/g1_nav
read -r -p "PC2无线IP：" G1_PC2_IP
git submodule update --init --recursive
rsync -a --relative \
  --exclude='.git' --exclude='__pycache__' --exclude='*.pyc' \
  --exclude='src/g1_nav/simulation/' --exclude='src/g1_nav/tests/' \
  --exclude='src/g1_nav/bringup/simulation.launch.py' --exclude='config/generated/' \
  --exclude='third_party/ros/FAST_LIO_ROS2/PCD/' --exclude='third_party/ros/FAST_LIO_ROS2/Log/' \
  --exclude='third_party/ros/FAST_LIO_ROS2/build/' --exclude='third_party/ros/FAST_LIO_ROS2/install/' \
  --exclude='third_party/ros/FAST_LIO_ROS2/log/' \
  ./scripts ./src ./config ./third_party ./docs ./README.md ./设计原理.md \
  "unitree@$G1_PC2_IP:~/g1_nav/"
rsync -a --relative --exclude='.*' --exclude='*.db' --exclude='*.db-*' --exclude='305.pcd' \
  maps/305 maps/room_01 "unitree@$G1_PC2_IP:~/g1_nav/"
```

这是首次复制，不带仿真后端、扫描原件、数据库、旧日志或本机编译缓存。地图必须有 `map.pcd`、`map.yaml`及yaml指定的图片；有标定点时同时保留 `stations.yaml`。

已有PC2配置时，先备份并排除 `config/hardware.yaml`、`config/camera.yaml`，不要用自己电脑的网卡/IP覆盖PC2配置。更新时不用 `--delete` 清理PC2地图或记录。

**PC2执行**，准备上游FAST-LIO要求的日志目录：

```bash
mkdir -p ~/g1_nav/logs/development/fast_lio
if [ ! -e ~/g1_nav/third_party/ros/FAST_LIO_ROS2/Log ]; then
  ln -s ../../../logs/development/fast_lio ~/g1_nav/third_party/ros/FAST_LIO_ROS2/Log
fi
```

## 4. PC2安装运行环境并编译（只做一次）

以下全部在 **PC2** 执行。

### 检查Docker

```bash
docker --version
docker info
```

这台PC2已经安装Docker。若报socket permission denied：

```bash
sudo usermod -aG docker "$USER"
```

退出SSH并重新登录，再运行 `docker info`。不要反复重装Docker。设备没有Docker时，由部署人员先安装适合原厂系统的Docker环境。

### 构建镜像

安装清单已随项目提供：[config/pc2.Dockerfile](../config/pc2.Dockerfile)。已有同名镜像时可跳过：

```bash
cd ~/g1_nav
mkdir -p logs/development
set -o pipefail
docker build --network host --platform linux/arm64 \
  --build-arg NAV_UID="$(id -u)" --build-arg NAV_GID="$(id -g)" \
  -f config/pc2.Dockerfile -t g1-nav:humble config \
  2>&1 | tee logs/development/pc2_image.log
```

需要联网下载官方Humble基础镜像和依赖。完成后 `docker image inspect g1-nav:humble --format '{{.Architecture}}'` 应显示 `arm64`。下载或安装失败先解决对应错误，不继续后面的创建步骤。

### 创建一个容器

先查 `docker ps -a --filter name=g1-nav`。已有时只执行start，不重复create：

```bash
docker create --name g1-nav --hostname g1-nav --runtime=runc --platform linux/arm64 \
  --network host --ipc host --env TZ=Asia/Shanghai \
  --mount type=bind,src="$HOME/g1_nav",dst=/home/unitree/g1_nav \
  g1-nav:humble
docker start g1-nav
```

容器启动后提供Humble运行环境，此时不运行导航、不驱动机器人。宿主机 `~/g1_nav` 与容器 `/home/unitree/g1_nav` 指向同一份项目文件，地图和日志可直接从PC2宿主机取回。

### 安装SDK并编译

```bash
cd ~/g1_nav
set -o pipefail
docker exec -it -w /home/unitree/g1_nav g1-nav bash -c '
set -e
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e ./third_party/unitree_sdk2_python
bash scripts/start.sh build
' 2>&1 | tee logs/development/pc2_build.log
```

源码在项目内，编译缓存自动放在容器用户的 `~/.cache/g1_nav/workspaces/`，不复制x86电脑的缓存。正常stop/start保留缓存；删掉容器后需要重新安装SDK并编译。

## 5. PC2配置和无线配置

**PC2执行：**

```bash
nano ~/g1_nav/config/hardware.yaml
```

核对以下键，其余轮廓、安装外参、速度、容差等保留项目配置。不要用片段覆盖整个文件：

```yaml
network_interface: eth0
host_ip: 192.168.123.164
lidar_ip: 192.168.123.120
cyclonedds_prefix: /opt/unitree-cyclonedds
ros_domain_id: 42
map_name: room_01                # 在305实际场地测试时改为305
hardware_verified: true         # 完成设备、安装方式和网卡核对后设置

dds:
  navigation: cyclonedds
  camera: cyclonedds
```

保存后 **PC2执行：**

```bash
docker exec -it -w /home/unitree/g1_nav g1-nav bash scripts/start.sh config
```

操作电脑按[用户指南第1、2节](G1_PC2用户使用.md#1-准备自己的电脑首次使用)准备所需依赖、填写 `config/wireless.yaml`，执行 `wireless configure`。该命令统一两端为CycloneDDS、生成两端无线XML，并在PC2容器重新生成运行配置；原通信配置保存到开发备份目录。运行时使用的机内硬件配置在PC2，本机配置不会自动覆盖它。

已存在的容器若提示缺少 `rmw_cyclonedds_cpp`，在**PC2宿主机**补装ROS插件，再重新启动建图；原生SDK的CycloneDDS库不代替ROS插件：

```bash
docker exec -u 0 g1-nav bash -c \
  'apt-get update && apt-get install -y --no-install-recommends ros-humble-rmw-cyclonedds-cpp'
```

## 6. 检查和交接

先停止原来外接电脑上运行的导航、雷达和SDK速度桥接，保留厂家运控服务。

**PC2终端先做无运动检查，日志进入开发目录：**

```bash
docker exec -it -e ROS_LOG_DIR=/home/unitree/g1_nav/logs/development/pc2_check_ros \
  -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh navigation enable_motion:=false rviz:=false camera:=false \
  evaluation_dir:=logs/development
```

本机另一个终端可查看：

```bash
cd ~/g1_nav
source scripts/env.sh navigation
rviz2 -d config/rviz/navigation.rviz
```

确认地图、机器人位置朝向、关节模型、雷达、代价图正常。PC2另一个SSH终端查看负载：

```bash
docker stats --no-stream g1-nav
```

检查结束在PC2导航终端按Ctrl+C，等待报告。然后按[用户指南第3节](G1_PC2用户使用.md#3-启动导航)验证无线启动、两端日志取回，再由现场人员进行短距离行走、绕障及站位验收。

还需交接下列功能：

| 功能 | 验收内容与操作入口 |
|---|---|
| 标定点导航 | capture保存当前站位、set按坐标存点、go执行；见[第4节](G1_PC2用户使用.md#4-保存和执行标定点) |
| 建图和两端地图 | 用新map_name启动mapping，停稳后先save再退出，PCD/二维图/YAML/数据库复制到本机；见[第5节](G1_PC2用户使用.md#5-建图和切换地图) |
| SSH启动导航 | 登录PC2，在容器中运行导航；见[第3节](G1_PC2用户使用.md#通过ssh在pc2启动) |
| 可选相机数据 | 除彩色显示外，确认深度、内参、点云和IMU的原始话题按需可读；见[第6节](G1_PC2用户使用.md#6-相机数据) |

交接前确认：预置地图齐全；机内通信、定位正常；能保存和执行点位；新建地图及导航记录能取回到本机；可选显示和相机数据入口可用。离线编译通过不能代替现场导航验收。

## 7. 可选相机准备

相机不参与基础导航，可以最后再配。该项目既有相机方案使用PC2宿主机上的 **ROS2 Foxy + RealSense SDK + `~/realsense_ws`**，不在Humble导航容器里重复开启USB设备。

**PC2检查原有环境：**

```bash
source /opt/ros/foxy/setup.bash
source ~/realsense_ws/install/setup.bash
ros2 pkg prefix realsense2_camera
ros2 pkg prefix rmw_cyclonedds_cpp
```

缺少时先按[RealSense ROS驱动说明](https://github.com/IntelRealSense/realsense-ros/tree/4.51.1)准备与Foxy匹配的驱动、SDK和CycloneDDS；不要混用Noetic节点与ROS2话题。本项目原有相机环境的SDK库位于 `/opt/ros/noetic/lib/aarch64-linux-gnu`，相机启动器会加载它；其他安装位置需核对实际动态库路径。

环境具备后，**本机**核对 `config/camera.yaml`：`pc2`为当前无线登录地址，`receiver_address`为本机无线IP，`workspace`为PC2的 `/home/unitree/realsense_ws`，ROS域42。`wireless configure`会更新两个无线地址。

首次安装本项目相机服务：

```bash
bash scripts/start.sh camera setup
```

按提示输入SSH和sudo密码。它配置专用SSH密钥、采集参数及PC2的 `g1-camera.service`，不会启动导航，也不设开机自动采集。然后按[用户指南相机部分](G1_PC2用户使用.md#6-相机数据)使用 `camera start / restart / stop`，读取彩色、深度、红外、点云和IMU。

## 8. 更新和备份

- 每次更新先退出导航，备份PC2的config、maps和日志；只同步需要的代码。
- 更新C++后在PC2重新 `bash scripts/start.sh build`；硬件配置更改后重新 `config`。
- 日常无线记录在两端 `logs/wireless/`；安装和开发验证在 `logs/development/`；普通本机测试在 `logs/evaluation/`。
- 换Wi-Fi按[用户说明的有线配网步骤](G1_PC2用户使用.md#2-给g1连接wi-fi)，不重装容器。
- 仅修改自己电脑的文件不会同步PC2；代码、文档和配置需按需复制，并在PC2重新编译、生成及验证。
- 地图更新成功并校验后，清理临时旧图备份与重复大文件，保留原始扫描、当前地图、测试记录及必要校验信息。

架构、参数依据和记录机制见[设计原理](../设计原理.md#11-pc2机载部署与操作端边界)。
