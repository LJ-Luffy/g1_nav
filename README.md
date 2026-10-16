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
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-opencv python3-matplotlib \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rtabmap-ros \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-robot-state-publisher \
  ros-humble-rmw-cyclonedds-cpp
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
| `dds.navigation` / `dds.camera` | 导航与相机的 ROS 2 DDS 类型，可选 `fastdds`、`cyclonedds` |
| `cyclonedds_prefix` | 宇树 SDK 原生 Cyclone DDS 安装目录，默认 `~/cyclonedds/install` |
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

导航会自动启动 PC2 相机，在 RViz 左下显示画面，右侧为地图。首次使用先完成 [相机配置](#5-相机)。不需要自动启动相机时加 `camera:=false`；相机启动失败不影响导航。

最终速度出口会检查实时障碍、刹停距离和数据时间；控制器停止或输入过时会输出零速度。相关参数见 [配置说明](config/README.md)。

RViz 中用 **2D Pose Estimate** 设置机器人实际位置，并拖动箭头指定朝向。重启后机器人不在原建图起点附近时，需要重新设置初始位姿；定位尚未确认时，地图中的机器人模型可能不显示。确认模型位置和朝向正确后，再用 **2D Goal Pose** 设置目标点。

需要实机移动时，先结束上面的导航进程，让机器人处于可用行走状态，再启动：

```bash
bash scripts/start.sh navigation enable_motion:=true
```

导航需要同一地图目录中的 `map.pcd`、`map.pgm`、`map.yaml`。算法与控制逻辑见 [设计原理](设计原理.md)，调参见 [配置说明](config/README.md)。

导航默认独立记录测试数据。结束时按 **Ctrl+C**，等待报告生成；在项目 `logs/evaluation/本次测试目录/` 打开 `report.html`，查看目标结果、估计误差、轨迹、停顿和相机稳定性。关闭开关、CSV 和重新生成报告的方法见 [导航评价](logs/evaluation/README.md)。

## 5. 相机

相机通过 USB 接在 PC2 上；PC2 的 `~/realsense_ws` 需已能正常采集图像。以下配置用于从自己的电脑远程启停相机。

**首次配置：在自己的电脑执行。** 确认机器人已开机、网线已连接，然后运行：

```bash
cd ~/g1_nav
bash scripts/start.sh camera setup
```

按提示在当前终端输入 PC2 登录密码及 sudo 密码。已完成配置的电脑跳过此步。

**导航时：**运行原来的导航命令即可自动启动相机并显示画面，不用再 SSH 登录 PC2。

**独立使用：在自己的电脑执行，其他项目也可使用。**

```bash
bash scripts/start.sh camera start    # 启动并等待实际图像到达
bash scripts/start.sh camera stop     # 停止采集
```

关闭导航或终端后相机继续采集，需要停止时执行 `camera stop`。PC2 关机后停止，下次运行导航时重新启动。

相机由独立进程接收，导航 RViz 通过本机话题显示最新帧。修改采集或传输参数后，执行 `bash scripts/start.sh camera restart` 同步到 PC2 并应用。

更多命令与独立显示方法见 [操作入口](scripts/README.md)，相机参数见 [配置说明](config/README.md#相机配置)，传输和服务原理见 [设计原理](设计原理.md#相机)。

## 项目目录

| 路径 | 内容 |
|---|---|
| [config/](config/README.md) | 人工配置、行为树、RViz 配置及生成配置 |
| [scripts/](scripts/README.md) | 统一入口和内部实现 |
| [launch/](launch/README.md) | 建图、导航的节点启动组合 |
| [maps/](maps/README.md) | 地图 |
| [logs/](logs/README.md) | 本机导航评价数据和图表报告 |
| [ros2_ws/](ros2_ws/README.md) | ROS 工作空间、算法源码和编译说明 |
