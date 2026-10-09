# G1 雷达建图与导航

使用 G1 原装 MID360S 雷达建图，保存三维点云和二维地图，再通过 GICP 定位、Nav2 导航控制机器人移动。

环境：**Ubuntu 22.04、ROS 2 Humble、Python 3**。统一使用 `/usr/bin/python3`。

## 1. 首次部署

已部署好的电脑可以直接从第 2 步开始。新电脑先安装 [ROS 2 Humble 桌面版](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，然后把本项目放到 `~/g1_nav`。

<details>
<summary>展开首次部署命令</summary>

安装依赖并拉取项目子模块：

```bash
cd ~/g1_nav
sudo apt update
sudo apt install build-essential cmake git libssl-dev libapr1-dev \
  python3-dev python3-pip python3-setuptools python3-wheel \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-opencv \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rtabmap-ros \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-robot-state-publisher
git submodule update --init --recursive
cp ros2_ws/src/livox_ros_driver2/package_ROS2.xml ros2_ws/src/livox_ros_driver2/package.xml
```

安装 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2/tree/v1.3.1)。已安装时跳过这一段：

```bash
git clone --branch v1.3.1 --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/Livox-SDK2/build --parallel 2
sudo cmake --install ~/Livox-SDK2/build
sudo ldconfig
```

安装宇树接口所需的 [Cyclone DDS 和 Python SDK](https://github.com/unitreerobotics/unitree_sdk2_python#installation)。已安装时跳过这一段：

```bash
git clone --branch 0.10.2 --depth 1 https://github.com/eclipse-cyclonedds/cyclonedds.git ~/cyclonedds
cmake -S ~/cyclonedds -B ~/cyclonedds/build \
  -DCMAKE_INSTALL_PREFIX="$HOME/cyclonedds/install" -DBUILD_EXAMPLES=OFF
cmake --build ~/cyclonedds/build --parallel 2
cmake --install ~/cyclonedds/build
export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
/usr/bin/python3 -m pip install --user --no-binary=cyclonedds 'cyclonedds==0.10.2'
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e ./unitree_sdk2_python
```

编译 ROS 工作空间：

```bash
source /opt/ros/humble/setup.bash
cd ~/g1_nav/ros2_ws
MAKEFLAGS=-j1 colcon build --executor sequential --parallel-workers 1 --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ..
```

单任务编译适合这台 16 GiB 内存电脑。项目子模块中的 Livox 驱动版本为 `1.2.6`，支持 MID360S。

</details>

## 2. 配置机器人

编辑 [config/hardware.yaml](config/hardware.yaml)：

| 参数 | 填写内容 |
|---|---|
| `network_interface` | 电脑连接机器人的有线网卡名称 |
| `host_ip` / `lidar_ip` | 电脑有线 IP / 雷达 IP |
| `map_name` | 地图名称，默认 `room_01` |
| `cyclonedds_prefix` | Cyclone DDS 安装目录，默认 `~/cyclonedds/install` |
| `hardware_verified` | 核对网络、雷达安装外参和机器人尺寸后设为 `true` |

电脑网卡需先在系统网络设置中配置到机器人网段，例如 `192.168.123.222/24`；修改 YAML 不会修改系统网卡。机器人网段应通过有线网卡直连，不走代理。

在项目根目录生成配置，每次修改 `hardware.yaml` 后重新执行：

```bash
bash scripts/start.sh config
```

配置写入 `config/generated/`。更多参数说明见 [config/README.md](config/README.md)。

## 3. 建图和保存

终端一，启动建图并用遥控器带机器人覆盖环境：

```bash
bash scripts/start.sh mapping sigterm_timeout:=60
```

终端二，进入同一个项目目录，保持建图节点运行并保存地图：

```bash
bash scripts/start.sh save
```

导出成功后，在建图终端按一次 **Ctrl+C**，等待数据库保存完成再关闭终端。地图保存在 `maps/<map_name>/`：

| 文件 | 用途 |
|---|---|
| `map.db` | 建图记录，可恢复建图或重新导出二维地图 |
| `map.pcd` | 三维地图，用于导航定位 |
| `map.pgm` + `map.yaml` | 二维地图，用于导航规划 |

建图正常退出后，有同次导出的 `map.db` 和 `map.pcd` 时，可以重新导出二维图：

```bash
bash scripts/start.sh save --offline
```

## 4. 导航

先启动定位和规划，默认只显示拟发送速度：

```bash
bash scripts/start.sh navigation
```

RViz 中用 **2D Pose Estimate** 设置机器人实际位置，并拖动箭头指定朝向。重启后机器人不在原建图起点附近时，需要重新设置初始位姿；定位尚未确认时，地图中的机器人模型可能不显示。确认模型位置和朝向正确后，再用 **2D Goal Pose** 设置目标点。

需要实机移动时，先结束上面的导航进程，让机器人处于可用行走状态，再启动：

```bash
bash scripts/start.sh navigation enable_motion:=true
```

导航需要同一地图目录中的 `map.pcd`、`map.pgm`、`map.yaml`。命令桥在点云、里程计、定位或导航指令失效时输出零速度。

全局和局部代价地图都接收去地面后的实时障碍，全局路径每秒重规划。膨胀半径为 40 cm、衰减系数为 10。默认无进展等待为 6 秒，正常原地转向也计入进展；失败后刷新两张代价地图的观测，等待 1 秒再最多重试一次。静态地图文件不会被清除。参数见 [配置说明](config/README.md)。

MPPI 在离目标超过 50 cm 时对过小的平移合速度增加代价，目标附近保留低速调整；这项评分不强制提高最终速度，也不替代碰撞检查。初始阈值为 0.12 m/s，仍需根据实机响应调节。

默认优先朝向路线向前走：朝向偏差超过约 40° 时先转身，回到约 15° 后继续走，小角度边走边调整。转身会检查完整轮廓及减速过程；空间不足时由全向 MPPI 找出路，仍可横移绕障。距目标 80 cm 内提前考虑目标箭头朝向，并保留到点微调。

需要和原来的行走方式对比时，把 `config/hardware.yaml` 的 `navigation.natural_walking` 改为 `false`，执行 `bash scripts/start.sh config` 后重新启动导航。修改 C++ 后先按部署步骤重新编译。

导航按每帧观测到的地面判断障碍高度，障碍标记和地面扫空使用不同点云，并过滤站立轮廓内部回波。无法可靠确认地面或测量时刻的 TF 时，导航点云暂停更新，命令桥按超时停车。RViz 默认显示障碍点，候选轨迹可按需开启。

日志同时显示请求速度和实际里程计速度；实机连续 3 秒有速度请求但没有明显运动时，会给出提示。

## 项目目录

| 路径 | 内容 |
|---|---|
| [config/](config/README.md) | 人工配置、行为树、RViz 配置及生成配置 |
| [scripts/](scripts/README.md) | 统一入口和内部实现 |
| [launch/](launch/README.md) | 建图、导航的节点启动组合 |
| [maps/](maps/README.md) | 地图 |
| [ros2_ws/](ros2_ws/README.md) | ROS 工作空间和编译说明 |
| [ros2_ws/src/](ros2_ws/src/README.md) | 雷达驱动、FAST-LIO、GICP 和机器人模型 |
| [设计原理.md](设计原理.md) | 建图、定位、规划和控制的关系 |
