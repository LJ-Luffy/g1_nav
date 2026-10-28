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
  ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2 ros-humble-rviz-default-plugins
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

启动前先用遥控器进入常规运控或走跑运控。项目允许 FSM `500/501`（常规运控）和 `801/802`（走跑运控），并打印当前编号。29 DOF设备的ai_sport从8.6.x.x版本起使用`802`，旧版`801`仍兼容；项目只检查当前状态，不自动切换模式。

同一用户、同一网卡的重复导航会在创建节点前被拒绝；实机速度发送进程另有独占检查。评价报告的“运动指令诊断”记录观测到的FSM、SDK实际调用频率和耗时，以及Nav2发零片段。发零包含正常到达与等待，不等于异常次数。

导航速度在 `config/hardware.yaml` 第6组修改：`max_forward_speed` 为前进上限（m/s），`max_yaw_speed` 为转向上限（rad/s）。修改后运行 `bash scripts/start.sh config`，再重启导航。上限不是全程平均速度，末段位置和朝向调整会减速。

MPPI在净空、稳定直线行进时偏好约前进上限70%的巡航速度（当前约0.35 m/s），转弯、近障及目标附近逐渐撤去这项偏好。它是轨迹评分中的软目标，实际速度仍由规划、加减速限制和机器人响应共同决定。

速度桥接启动失败或意外退出时，本次导航会退出并保存错误，避免界面仍接受目标却没有执行链。FSM查询只对发现阶段的发送失败或超时最多尝试3次，不会自动切换模式或放行未知状态。

目标坐标表示机器人脚下导航中心的位置。位置、朝向满足容差，且平移低于 0.02 m/s、转向低于 0.03 rad/s 连续 0.8 秒才算到达；这是定位估计下的判定，真实精度需独立测量。默认使用 **Smac 2D＋矩形路线复核＋MPPI Omni**，普通行进偏好前进，避障和目标附近调整允许横移、后退。

完成停稳确认后，终端会显示“目标位姿已达标，连续停稳确认完成”，随后 Nav2 输出 `Goal succeeded`。RViz机器人上方只有绿色 `ARRIVED` 表示已到达；`NAVIGATING`、`WAITING`、`RECOVERING` 都表示尚未完成。行进中暂时停车也可能是在避障或等待；完成前另设目标，旧任务记为“换目标”。

无可行路线时保留目标重规划；持续无进展且重试仍失败时，站稳后按当前地图和实测障碍点检查前后、左右和斜向，通过完整扫掠检查后低速短移20～50 cm再规划。某个方向失败后，可在站稳、重新检查后换安全方向；同一位置不重复同一方向。到达位置附近后，安全空间允许时单独完成最终朝向，再确认停稳。墙内、地图外等无效目标会报告失败。规则见 [行为树说明](config/bt/README.md)。

行人离开后，清障射线会移除旧动态障碍；未再看到、也没有被其他物体遮挡的旧记录，近身最多保留3秒、其他位置0.8秒。持续可见的障碍及静态地图墙体仍保留，雷达断流时停车，不靠清空地图继续行走。

导航默认自动启动相机；尚未配置相机时，在命令末尾加 `camera:=false`。相机设置见下一节。

### 保存工位并反复到达

标定点是“机器人站在哪里、面朝哪里”的记录。例如 `bench_a` 表示工作台前的站位，`home` 表示你选定的返回点；这些名称由你起名，`home` 没有预设坐标。机械臂取放和实验动作由上层执行。

保存一个点有三种方式：在RViz选点、记录机器人当前位置、直接输入坐标。**选一种即可，不需要三种都执行。** 下面先介绍在RViz选点，另外两种方法见下方。

**第一步：标定，只保存，不走动。** 先启动导航、确认定位正确。在另一个终端执行：

```bash
cd ~/g1_nav
bash scripts/start.sh points teach bench_a
```

接着在 RViz 顶部点击 **Mark Station**，在空地上拖出位置和最终朝向。终端提示“已保存”后完成标定；**标定不会让机器人移动**。例如将工作台前的站位保存为 `bench_a`，再以同样方法保存 `home`。

**第二步：执行某一个点。** 保持导航运行，执行：

```bash
bash scripts/start.sh points list        # 查看当前地图保存了哪些点
bash scripts/start.sh points go bench_a  # 从当前位置导航到工作台前，按保存朝向站稳
```

实机行走需使用 `navigation enable_motion:=true`。只写 `bench_a` 就只去工作台，成功后留在那里，不会自动返回。命令完成前会等待位置、朝向及停稳确认，默认再停留2秒。按 Ctrl+C 取消当前任务。

**可选：反复测试。** `bash scripts/start.sh points go bench_a home --repeat 3` 表示：工作台→返回点→工作台→返回点→工作台→返回点，共6个目标。每点成功后再发下一个，某点失败则停止后续目标。测试期间不要同时用2D Goal Pose发新目标。报告会记录每个点名和轮次。

**另一种保存方法：记住机器人现在站的位置。** 例如机器人已经站在工作台前、面向工作台，确认RViz显示的位置和朝向正确，等它站稳后执行：

```bash
bash scripts/start.sh points capture bench_a
```

程序会把机器人当前定位的位置和朝向记为 `bench_a`。这条命令只记录当前位置，不会移动机器人。以后执行 `bash scripts/start.sh points go bench_a`，机器人就会回到这个位置，并调整成保存时的朝向。

**知道地图坐标时，也可以直接填写。** 例如：

```bash
bash scripts/start.sh points set bench_a 1.2 2.0 90
```

表示把地图上 **x＝1.2米、y＝2.0米、朝向＝90°** 的位置保存为 `bench_a`，同样只保存、不移动。角度按地图坐标计算：0°沿X轴正方向，90°沿Y轴正方向。不熟悉坐标时，使用RViz选点或 `capture` 即可。

**修改已经保存的点。** 如果 `bench_a` 已经存在，直接保存会提示同名点已存在。确认要更新它时，在保存命令末尾加 `--replace`。例如把它改为机器人现在的站位：

```bash
bash scripts/start.sh points capture bench_a --replace
```

这会替换原来的 `bench_a`，其他点保持原样。重新用RViz选点时可执行 `bash scripts/start.sh points teach bench_a --replace`，然后用Mark Station选新位置和朝向。

**保存在哪里、什么时候需要重标？** 程序会自动保存点位文件，不需要手动填写。例如当前使用 `room_01` 地图时，文件是 `maps/room_01/stations.yaml`，下次打开同一张地图仍可按点名导航。

点记录的是这张地图上的坐标。重新建图或修改地图后，同一组坐标可能对应别的位置，因此程序会拒绝直接使用旧点。此时先把原来的 `stations.yaml` **改名留作备份**（例如 `stations_old.yaml`，使用未被占用的文件名），再在新地图上重新标点。仅复制备份、仍把旧文件留在原名下，程序仍会读到旧点。地图没有变化时，不需要重复标定。

### 上层实验程序如何调用

导航是常驻的底层服务。上层决定下一步去哪个工位，再调用一个点；得到成功结果后才启动对应实验动作。例如Python程序：

```python
import subprocess

station = "bench_a"  # 由实验流程选择，不需要重新在地图上点选
result = subprocess.run(
    ["bash", "scripts/start.sh", "points", "go", station],
    cwd="/home/nb2624/g1_nav",
)
if result.returncode == 0:
    print("已到工作台并站稳，可以进入上层实验步骤")
else:
    print("导航未完成，由上层决定重试、等待或终止实验")
```

上层程序每次只调用 `points go 点名` 即可。返回码0表示导航成功并完成停稳确认，1表示执行失败，130表示用户中断；参数错误通常为2。向该命令进程发送SIGTERM也会尝试取消它自己的导航目标。保持单一任务调度者，等上一次调用返回后再发下一点。若上层原生使用ROS 2，可读取并校验点位文件，通过标准 `/navigate_to_pose` Action发送 `map` 坐标目标，消费其结果及反馈；现成CLI已封装地图校验、点名记录和取消处理。

RViz中蓝线表示当前全局计划，橙红线表示局部参考，橙色箭头和名称表示保存的点；不展示已走路线。代价图已降低透明度；实时点云默认隐藏，可在 Displays 中打开。显示和操作说明见 [RViz配置](config/rviz/README.md)。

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

**默认使用传感器建出的地图。** 首次使用某个后端、场景，或修改场景后，先建图并保存；已有匹配的地图则可跳过。以 Gazebo 普通实验室为例：

```bash
# 终端一：启动建图（默认不放入行人），可用三维窗口观察
bash scripts/start.sh simulation backend:=gazebo scene:=normal task:=mapping gui:=true

# 终端二：短时移动，结合RViz覆盖各通道；每条命令结束会停车
bash scripts/start.sh simulation drive 0.20 0 0 5    # 前进约1米
bash scripts/start.sh simulation drive 0 0 0.20 5    # 转向约1弧度
# 上面只是操作示例，不是完整巡回；需检查空间并补扫整个环境
bash scripts/start.sh simulation save
```

保存成功后在终端一按 Ctrl+C，再启动下面的导航。MuJoCo或复杂实验室只需在建图与导航命令中同时改 `backend`、`scene`。地图位于 `maps/<后端>_<场景>/`；使用与实机相同的 **FAST-LIO → RTAB-Map → 地图导出** 流程，未建图时不会退回几何真值图。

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

在另一个终端，可标定和重复测试当前仿真地图上的点：

```bash
bash scripts/start.sh points --simulation teach bench_a
bash scripts/start.sh points --simulation teach home
bash scripts/start.sh points --simulation go bench_a home --repeat 3
```

操作与实机相同，`--simulation` 连接仅本机的仿真域。结束导航后自动保存评价报告。原有几何地图和固定坐标模板只保留作显式对照试验，见 [仿真说明](simulation/README.md#几何先验对照试验)。

例如完成普通实验室建图后，在导航电脑终端执行：

```bash
cd /home/nb2624/g1_nav
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=true
```

等待 RViz 显示机器人和地图，用 **2D Goal Pose** 在起点前方空地选一个目标，拖动箭头指定最终朝向。Gazebo 窗口用于看三维场景，目标在 RViz 设置。终端显示 `Goal succeeded` 后再选下一点；结束时按 **Ctrl+C**，按终端输出的位置打开 `report.html`。

仿真默认运行 FAST-LIO＋GICP；模拟传感器与实机仍有差异。仿真建图、手动控制、限额和差异见 [仿真说明](simulation/README.md)。

## 7. 导航评价

结束导航时按 **Ctrl+C**，等待报告生成，在 `logs/evaluation/<测试目录>/` 打开 `report.html`。先看概况、每个目标的结果与原因，再看轨迹和蓝色速度趋势线；失败目标可筛选，点击编号可查看详情。规划器、频率、原始速度和诊断曲线可展开查看。

`logs/evaluation/` 保存日常导航测试；开发回归、编译检查、场景截图和地图重建记录单独放在 [logs/development/](logs/development/README.md)。开发验证运行时使用 `evaluation_dir:=logs/development`，日常启动命令不需要修改。

速度趋势通常每1秒取平均，便于看快慢；例如0.3 m/s约为每秒平移30 cm。原始采样和停顿统计保留，转向速度单独显示。

实机的速度来自里程计估计；Gazebo、MuJoCo 还会记录物理引擎真值，叠加真实轨迹，并单独列出真实到达误差、定位偏差和真值容差是否达标。新建的SLAM仿真地图会随保存记录独立的关键帧坐标参考，供评价对齐；真值只用于评价。旧地图没有该参考时需重新建图保存，报告隐藏无数据的真值提示和空表格，真值速度仍可显示。方法见 [仿真说明](simulation/README.md#slam地图的真值评价)。

```bash
bash scripts/start.sh report                # 重新生成最近一次报告
bash scripts/start.sh report logs/evaluation/某次测试目录
```

原始数据为 `goals.csv`、`trace.csv`。统计口径及人工补充数据见 [评价说明](logs/evaluation/README.md)。

## 其他文档

[配置与调参](config/README.md) · [全部操作命令](scripts/README.md) · [设计原理](设计原理.md) · [工作空间与编译](ros2_ws/README.md) · [仿真](simulation/README.md) · [地图](maps/README.md)
