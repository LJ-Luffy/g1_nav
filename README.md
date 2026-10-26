# G1 雷达建图与导航

基于 MID360S、FAST-LIO、RTAB-Map、GICP 和 Nav2，实现宇树 G1 建图、定点导航及实时避障。支持 D435i 相机显示、导航评价，以及 Gazebo / MuJoCo 仿真。

- **导航电脑**：Ubuntu 22.04、ROS 2 Humble，使用系统 `/usr/bin/python3`。
- **机器人**：G1 29自由度，MID360S 雷达；实机运动通过宇树高层速度接口控制。
- **相机可选**：D435i 通过 USB 接 PC2，PC2 使用 Ubuntu 20.04、ROS 2 Foxy。

以下命令均在导航电脑执行，项目默认放在 `~/g1_nav`。已部署的电脑从第2节开始。

## 1. 首次部署

先按 [ROS 2 官方说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 **Humble Desktop**，再获取项目和依赖：

```bash
git clone --recurse-submodules https://github.com/LJ-Luffy/g1_nav.git ~/g1_nav
cd ~/g1_nav
sudo apt update
sudo apt install build-essential cmake git libssl-dev libapr1-dev libeigen3-dev libpcl-dev \
  python3-dev python3-pip python3-setuptools python3-wheel python3-venv \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  python3-opencv python3-matplotlib nlohmann-json3-dev \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rtabmap-ros \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-robot-state-publisher \
  ros-humble-rmw-cyclonedds-cpp
cp ros2_ws/src/livox_ros_driver2/package_ROS2.xml ros2_ws/src/livox_ros_driver2/package.xml
```

如果项目已下载，进入项目后执行 `git submodule update --init --recursive` 补齐子模块。

安装 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2/tree/v1.3.1)；已安装相同版本可跳过：

```bash
git clone --branch v1.3.1 --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/Livox-SDK2/build --parallel 2
sudo cmake --install ~/Livox-SDK2/build
sudo ldconfig
```

安装 [宇树 Python SDK](https://github.com/unitreerobotics/unitree_sdk2_python#installation) 所需的 Cyclone DDS；已配置好可跳过：

```bash
git clone --branch 0.10.2 --depth 1 https://github.com/eclipse-cyclonedds/cyclonedds.git ~/cyclonedds
cmake -S ~/cyclonedds -B ~/cyclonedds/build \
  -DCMAKE_INSTALL_PREFIX="$HOME/cyclonedds/install" -DBUILD_EXAMPLES=OFF
cmake --build ~/cyclonedds/build --parallel 2
cmake --install ~/cyclonedds/build
export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd ~/g1_nav
/usr/bin/python3 -m pip install --user --no-binary=cyclonedds 'cyclonedds==0.10.2'
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e ./unitree_sdk2_python
```

需要 **Gazebo** 时，在编译前额外安装以下依赖；仅使用 MuJoCo 可跳过：

```bash
sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6-dev
```

编译工作空间。单任务编译可降低内存占用：

```bash
source /opt/ros/humble/setup.bash
cd ~/g1_nav/ros2_ws
MAKEFLAGS=-j1 colcon --log-base "$HOME/.cache/g1_nav/colcon" build \
  --executor sequential --parallel-workers 1 --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ~/g1_nav
```

后续使用 `start.sh` 时会自动加载 ROS 和工作空间环境。

## 2. 配置机器人

将电脑有线网卡配置到机器人网段，例如 `192.168.123.222/24`。编辑 [config/hardware.yaml](config/hardware.yaml)：

| 参数 | 填写内容 |
|---|---|
| `network_interface` | 连接机器人的有线网卡名称，可用 `ip -br address` 查看 |
| `host_ip` / `lidar_ip` | 电脑有线 IP / 雷达 IP |
| `map_name` | 本次使用或保存的地图名称 |
| `robot_length` / `robot_width` | 导航基础轮廓的总长、总宽，单位米 |
| `hardware_verified` | 核对网络、安装外参和尺寸后设为 `true` |

DDS 默认统一为 CycloneDDS。更换雷达安装位置时，还需核对 [内部外参](scripts/internal/common.py) 和 [机器人模型](config/robot_models.yaml)。配置值不会代替系统网卡设置。

修改后生成运行配置，再启动或重启建图、导航：

```bash
bash scripts/start.sh config
```

更多可调参数见 [配置说明](config/README.md)。

## 3. 建图与保存

仓库中的地图仅适用于对应场地。新环境先建图；新地图使用不同的 `map_name`。

```bash
# 终端一：启动建图，用遥控器带机器人覆盖环境
bash scripts/start.sh mapping sigterm_timeout:=60

# 终端二：进入 ~/g1_nav，保持建图运行并保存地图
bash scripts/start.sh save
```

导出成功后，在建图终端按 **Ctrl+C**，等待数据库保存完成。文件位于 `maps/<map_name>/`：

| 文件 | 用途 |
|---|---|
| `map.db` | 建图记录，支持继续建图和离线导出 |
| `map.pcd` | 三维定位地图 |
| `map.pgm` + `map.yaml` | 二维规划地图 |

建图正常退出后，可用 `bash scripts/start.sh save --offline` 重新导出二维图。保存方式见 [地图说明](maps/README.md)。

## 4. 实机导航

让机器人站稳并解开、移走吊带。先检查定位和规划，此命令**不发送实机运动指令**：

```bash
bash scripts/start.sh navigation
```

1. 核对 RViz 中机器人位置和朝向。若位置不正确或模型未显示，用 **2D Pose Estimate** 设置实际初始位姿，等待定位匹配。
2. 用 **2D Goal Pose** 拖出目标位置和最终朝向。
3. 确认定位与规划正常后，退出当前导航，再启用实机运动：

```bash
bash scripts/start.sh navigation enable_motion:=true
```

目标坐标表示机器人脚下导航中心的位置。位置、朝向满足容差，且平移低于 0.02 m/s、转向低于 0.03 rad/s 连续 0.8 秒才算到达；这是定位估计下的判定，真实精度需独立测量。默认使用 **Smac 2D＋矩形路线复核＋MPPI Omni**，普通行进偏好前进，避障和目标附近调整允许横移、后退。

完成停稳确认后，终端会显示“目标位姿已达标，连续停稳确认完成”，随后 Nav2 输出 `Goal succeeded`。行进中暂时停车也可能是在避障或等待；完成前另设目标，旧任务记为“换目标”。

无可行路线时保留目标等待；近障卡住且近期退路、当前后方均安全时，允许一次短距离后退再规划。墙内、地图外等无效目标会报告失败。规则见 [行为树说明](config/bt/README.md)。

导航默认自动启动相机；尚未配置相机时，在命令末尾加 `camera:=false`。相机设置见下一节。

## 5. 相机

PC2 需先装好 RealSense SDK 和 ROS 2 驱动，并能从 `~/realsense_ws` 启动 D435i。前置条件和参数见 [相机配置](config/README.md#相机配置)。

编辑 [config/camera.yaml](config/camera.yaml)，核对 PC2 登录地址、工作空间、图像话题及电脑有线 IP，再在导航电脑执行：

```bash
bash scripts/start.sh camera setup    # 首次配置 SSH 密钥和 PC2 服务，按提示输入密码
bash scripts/start.sh camera start    # 独立启动并检查实际图像
bash scripts/start.sh camera stop     # 停止 PC2 采集
```

完成后，导航会自动在 RViz 显示相机。关闭导航不会停止 PC2 采集；修改采集参数后运行 `camera restart`。状态、日志和独立订阅方法见 [操作入口](scripts/README.md)。

## 6. 仿真（Gazebo / MuJoCo）

两种后端均支持 **120㎡普通实验室**和 **384㎡复杂实验室**。仿真无需连接 G1，默认打开 RViz；`gui:=true` 额外打开三维窗口。

场景包含实验台、通风柜、试剂柜、分析天平、磁力搅拌器、带腿椅子、推车及移动行人。首次安装真实仪器外观模型：

```bash
bash scripts/start.sh simulation assets
```

选用 [ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets) 的3种仪器，下载约3.2 MiB原始模型，转换后缓存在本机；正常启动无需联网。模型许可为CC BY-NC 4.0，署名和许可随缓存保留。未安装时使用内置简化仪器，可加 `assets:=chemlab` 要求使用已安装模型。

**Gazebo：**刚体底座导航，关节运动用于显示。

```bash
# 普通实验室：同时打开 Gazebo 三维窗口和 RViz
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=true

# 复杂实验室：同时打开 Gazebo 三维窗口和 RViz
bash scripts/start.sh simulation backend:=gazebo scene:=complex gui:=true

# 只打开 RViz，节省图形资源
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=false
```

**MuJoCo：**29关节策略、力矩与接触动力学，同时运行导航。首次先安装独立依赖：

```bash
sudo apt install libglfw3 libgl1 libgomp1
bash scripts/start.sh simulation setup
```

选择一条启动命令：

```bash
# 普通实验室：120㎡，1名移动行人
bash scripts/start.sh simulation backend:=mujoco scene:=normal

# 复杂实验室：384㎡，三个实验区、3名移动行人
bash scripts/start.sh simulation backend:=mujoco scene:=complex

# 普通实验室，同时打开 MuJoCo 三维窗口和 RViz
bash scripts/start.sh simulation backend:=mujoco scene:=normal gui:=true

# 复杂实验室，同时打开 MuJoCo 三维窗口和 RViz
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

进入 RViz 后用 **2D Goal Pose** 设置目标。切换场景前按 **Ctrl+C** 退出当前仿真。大场景建议先只开 RViz。

MuJoCo三维窗口按 **F** 跟随机器人，按 **O** 俯瞰整个实验室；相机移动不影响物理仿真。

也可以自动执行固定目标序列，结束后自动保存评价报告。例如：

```bash
# 三个基础目标：等待导航就绪后自动执行，无需手动点目标
bash scripts/start.sh simulation backend:=mujoco scene:=normal test:=basic

# 在384㎡场景中依次靠近三个实验区的操作台，再返回起点
bash scripts/start.sh simulation backend:=mujoco scene:=complex test:=workstations
```

`test:=basic / workstations / patrol` 分别测试基础到达、工位靠近、跨区域巡检；两种后端均支持。保留 `test:=none` 或不填即可手动选点。执行自动序列时不要同时在RViz另发目标；接触外部障碍会终止本轮并记录原因。

例如第一次测试普通实验室，在导航电脑终端执行：

```bash
cd /home/nb2624/g1_nav
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=true
```

等待 RViz 显示机器人和地图，用 **2D Goal Pose** 在起点前方空地选一个目标，拖动箭头指定最终朝向。Gazebo 窗口用于看三维场景，目标在 RViz 设置。终端显示 `Goal succeeded` 后再选下一点；结束时按 **Ctrl+C**，按终端输出的位置打开 `report.html`。

仿真默认运行 FAST-LIO＋GICP；模拟传感器与实机仍有差异。仿真建图、手动控制、限额和差异见 [仿真说明](simulation/README.md)。

## 7. 导航评价

结束导航时按 **Ctrl+C**，等待报告生成，在 `logs/evaluation/<测试目录>/` 打开 `report.html`。先看概况、每个目标的结果与原因，再看轨迹和蓝色速度趋势线；失败目标可筛选，点击编号可查看详情。规划器、频率、原始速度和诊断曲线可展开查看。

速度趋势通常每1秒取平均，便于看快慢；例如0.3 m/s约为每秒平移30 cm。原始采样和停顿统计保留，转向速度单独显示。

实机的速度来自里程计估计；Gazebo、MuJoCo 还会记录物理引擎真值，叠加真实轨迹，并单独列出真实到达误差、定位偏差和真值容差是否达标。真值只用于评价。若使用SLAM地图而没有独立的世界坐标对齐，真值位置误差留空；真值速度仍可显示。

```bash
bash scripts/start.sh report                # 重新生成最近一次报告
bash scripts/start.sh report logs/evaluation/某次测试目录
```

原始数据为 `goals.csv`、`trace.csv`。统计口径及人工补充数据见 [评价说明](logs/evaluation/README.md)。

## 其他文档

[配置与调参](config/README.md) · [全部操作命令](scripts/README.md) · [设计原理](设计原理.md) · [工作空间与编译](ros2_ws/README.md) · [仿真](simulation/README.md) · [地图](maps/README.md)
