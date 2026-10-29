# 仿真目录

这里提供 **Gazebo Fortress底座导航**和 **MuJoCo关节步态导航**。两种后端共用普通/复杂实验室、配置生成器、建图定位和Nav2导航。无需连接机器人，每次只运行一套。

所有命令在项目根目录执行。首次ROS部署与编译见[主README](../README.md#1-首次部署)，算法及仿真模型说明见[设计原理](../设计原理.md#仿真模型与资源约束)。

## 依赖与可选模型

Gazebo依赖应在编译前安装，后安装时需重新编译工作空间：

```bash
sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6-dev
```

MuJoCo使用独立依赖与策略环境，首次执行：

```bash
sudo apt install libglfw3 libgl1 libgomp1
bash scripts/start.sh simulation setup
```

可选化学仪器外观，两种后端共用：

```bash
bash scripts/start.sh simulation assets
```

这会下载固定版本的通风柜、分析天平和磁力搅拌器模型，约3.2 MiB；启动时不下载。资产来自[ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)，原模型与派生网格为 **CC BY-NC 4.0**，作者和许可保存在缓存中。这里只使用外观及基础碰撞代理，不包含化学反应或仪器操作功能。清单见 [lab_assets.json](lab_assets.json) 与 [policy_assets.json](policy_assets.json)。

## 场景与导航

| 场景 | 面积 | 默认导航内容 |
|---|---|---|
| `normal` | 12×10 m，120㎡ | 实验台、通风柜、仪器、柜体、椅子、推车、1名行人 |
| `complex` | 24×16 m，384㎡ | 三个实验区、台柜与通道、3名行人 |

![复杂实验室仿真场景](../docs/images/lab-complex.png)

*复杂场景预览；资产选择会改变仪器外观。*

先按下一节保存对应后端、场景的SLAM地图。已有有效地图时任选一条：

```bash
# Gazebo：同时打开三维场景和RViz
bash scripts/start.sh simulation backend:=gazebo scene:=normal gui:=true
bash scripts/start.sh simulation backend:=gazebo scene:=complex gui:=true

# MuJoCo：同时打开关节步态窗口和RViz
bash scripts/start.sh simulation backend:=mujoco scene:=normal gui:=true
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

去掉 `gui:=true` 则只开RViz。等待定位和导航激活后，在RViz用 **2D Goal Pose** 拖出目标位置与朝向；仅展示当前路线。结束按Ctrl+C，等待报告输出后再切换场景。MuJoCo窗口按 **F** 跟随机器人、**O** 俯瞰，滚轮缩放。

## 建图与保存

默认导航读取传感器SLAM地图。缺少地图、场景或地图校验变化时会提示重建。例如MuJoCo普通实验室：

```bash
# 终端一：建图；可换backend:=gazebo或scene:=complex
bash scripts/start.sh simulation backend:=mujoco scene:=normal task:=mapping gui:=true

# 终端二：短时控制，依次为前向m/s、横向m/s、转向rad/s、秒数
bash scripts/start.sh simulation drive 0.20 0 0 5
bash scripts/start.sh simulation drive 0 0 0.20 5
# 上面只是操作示例；继续观察点云，覆盖各个区域并补扫
bash scripts/start.sh simulation save
```

手动控制限值为前后±0.25 m/s、横向±0.20 m/s、转向±0.30 rad/s，单次不超过30秒；到期发零。只在建图或仅步态模式使用，不与Nav2同时发速度。

建图默认不加入行人。保持建图进程运行直到保存成功，再按Ctrl+C退出；然后启动相同后端和场景的导航。文件位于 `maps/gazebo_normal/`、`maps/gazebo_complex/`、`maps/mujoco_normal/`、`maps/mujoco_complex/`，与实机分开。SLAM坐标起点约 `(0, 0)`，以RViz为准。

新建图保存时也记录供评价使用的固定真值坐标转换，真值不参与导航。旧地图无参考时需重建才能核验真实到达误差，原理见[真值评价](../设计原理.md#7-仿真与评价)。

## 标定点与障碍操作

先启动导航，在另一终端执行：

```bash
bash scripts/start.sh points --simulation capture home
bash scripts/start.sh points --simulation teach bench_a
# teach后用RViz的Mark Station选位置、拖朝向
bash scripts/start.sh points --simulation go bench_a home --repeat 3
```

这会“实验台→出发点”重复3轮，失败停止。标定点细节见[主README](../README.md#5-保存和使用标定点)。不要同时用RViz或另一个客户端发送目标。

移动当前仿真中的障碍，x/y为场景世界坐标（米），不一定与SLAM地图坐标重合：

```bash
bash scripts/start.sh simulation obstacle person_1 5 3
bash scripts/start.sh simulation obstacle chair 5 4
bash scripts/start.sh simulation obstacle cart 7 3
```

普通场景只有 `person_1`，复杂场景还有 `person_2`、`person_3`。移动已建入静态地图的家具不会自动修改地图，改变场景结构后需重建。

## 仅测试关节步态

```bash
bash scripts/start.sh simulation backend:=mujoco task:=walking gui:=true
# 另一终端，等待站稳后短时前进
bash scripts/start.sh simulation drive 0.20 0 0 5
```

此模式不启动雷达定位和Nav2，不提供自主避障。指令到期后策略保持站立。肩、肘、腕和腿部由关节策略控制；不包含灵巧手指，不能等同于实机闭源运控。

## 启动选项

| 选项 | 效果 |
|---|---|
| `gui:=true` / `rviz:=false` | 打开三维窗口 / 关闭RViz；默认只开RViz |
| `duration:=120` | 120个墙钟秒后退出，默认0不限时 |
| `evaluation:=false` | 不记录导航评价 |
| `evaluation_dir:=logs/development` | 开发验证报告单独存放 |
| `pedestrians:=auto` | 默认：导航中移动行人，建图中不加入行人 |
| `pedestrians:=false` | 导航中行人留在原地，建图中不加入行人 |
| `pedestrian_behavior:=crossing` | 行人不主动让行的压力测试，默认 `yielding` |
| `assets:=auto` / `builtin` / `chemlab` | 已安装则用仪器模型 / 仅内置模型 / 强制加载仪器模型 |
| `map_source:=slam` | 默认：传感器建图结果 |
| `map_source:=scene` | 几何先验对照，不能检验建图质量 |
| `localization:=lio` | 默认：FAST-LIO里程计 + GICP定位 |
| `localization:=ground_truth` | 仅配合scene模式调试规划控制，不能检验定位精度 |

### 几何先验固定目标对照

固定模板坐标属于场景世界，只适用于显式 `map_source:=scene` 模式：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=normal map_source:=scene test:=basic
bash scripts/start.sh simulation backend:=mujoco scene:=complex map_source:=scene test:=workstations
# 已打开scene模式导航时，在另一终端执行，不另开仿真
bash scripts/start.sh simulation route patrol
```

`basic` 测基础到达，`workstations` 测靠近工位，`patrol` 测跨区域巡检；Gazebo也支持。每点墙钟上限180秒，失败或碰撞会结束测试。SLAM地图上的反复到点测试应使用标定点命令。

## 与实机的对应及资源

| 项目 | 相同部分 | 仿真差异 |
|---|---|---|
| 导航 | 规划器、轮廓、容差、速度平滑及最终保护使用同一配置生成器 | 输出给仿真执行器，不使用实机SDK |
| 建图定位 | 默认FAST-LIO、RTAB-Map、GICP及同源过滤、外参 | 模拟雷达/IMU，独立仿真地图 |
| 行走 | 接收相同安全速度 | Gazebo刚体底座；MuJoCo关节策略、PD力矩及接触动力学 |
| 到达评价 | 同一目标与到达标准 | 仿真额外有独立真值；Gazebo只检测底座碰撞，MuJoCo检测关节机器人碰撞 |
| 通信 | ROS2接口 | 仿真为域84、仅本机，不连接PC2与机器人 |

启动检查算法配置差异，记录到缓存中的 `configuration_check.json`。模型近似及配置核对范围见[设计原理](../设计原理.md#仿真模型与资源约束)。仿真成功不能替代实机验证。

RViz目标30 FPS。整套仿真内存最多5 GiB、CPU最多4个逻辑核；导出最多2 GiB，并为桌面预留内存。不足时会拒绝启动。复杂场景卡顿时先去掉 `gui:=true`、关闭其他大内存程序；`rviz:=false` 不会停掉Gazebo雷达所需的渲染。

| 保存位置 | 内容 |
|---|---|
| `maps/<backend>_<scene>/` | 正式SLAM地图、元数据及标定点 |
| `logs/evaluation/` | 日常测试报告，见[评价说明](../logs/evaluation/README.md) |
| `logs/development/` | 改代码期间的复测、截图、编译及重建记录 |
| `~/.cache/g1_nav/simulation/` | 本次场景、配置、运行状态；MuJoCo结束状态快照 |
| `~/.cache/g1_nav/locomotion/` / `lab_assets/` | MuJoCo环境与策略 / 仪器模型和许可 |

## 文件索引

| 文件 | 职责 |
|---|---|
| [navigation.launch.py](navigation.launch.py) | 后端、任务与进程启动 |
| [lab_scene.py](lab_scene.py) / [lab.sdf](lab.sdf) | 实验室布局、物体与基础世界 |
| [lab_assets.py](lab_assets.py) / [lab_assets.json](lab_assets.json) | 仪器资产下载、校验与转换 |
| [prepare.py](prepare.py) | 场景、先验地图及运行参数准备 |
| [bridge.py](bridge.py) | 传感器适配、手动控制、保存及障碍操作 |
| [scenarios.py](scenarios.py) / [pedestrians.py](pedestrians.py) | 目标对照序列 / 行人移动 |
| [locomotion.py](locomotion.py) / [mujoco_bridge.py](mujoco_bridge.py) | 步态环境与模型 / 动力学、传感器和ROS接口 |
| [gazebo_visuals.cpp](gazebo_visuals.cpp) | Gazebo外观更新 |

离线检查可用 `python3 -m unittest discover -s simulation -p 'test_*.py'`。验证输出应保存到 `logs/development/`。
