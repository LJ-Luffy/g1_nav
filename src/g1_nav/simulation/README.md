# 仿真目录

这里提供 **Gazebo Fortress底座导航**和 **MuJoCo关节步态导航**。两种后端共用普通/复杂实验室、配置生成器、建图定位和Nav2导航。无需连接机器人，每次只运行一套。

所有命令在项目根目录执行。首次ROS部署与编译见[主README](../../../README.md#1-首次部署)，算法及仿真模型说明见[设计原理](../../../设计原理.md#仿真模型与资源约束)。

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

化学仪器与机械臂模型，两种后端共用；305详细场景需要先安装：

```bash
bash scripts/start.sh simulation assets
```

下载固定版本的通风柜、天平、搅拌器、烘箱、旋转蒸发仪、液相色谱仪、离心机、分散仪及机械臂，原件约39 MiB，安装时转换一次，启动时不下载。仪器来自[ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)，许可 **CC BY-NC 4.0**；机械臂来自[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc/universal_robots_ur5e)，模型许可 **BSD-3-Clause**，署名与许可保存在缓存。机械臂是固定姿态场景物体，不运行控制器；设备型号仅作外观参考。清单见 [lab_assets.json](assets/lab_assets.json) 与 [policy_assets.json](assets/policy_assets.json)。

## 场景与导航

| 场景 | 尺寸 / 面积 | 默认导航内容 |
|---|---|---|
| `normal` | 12×10 m，120㎡ | 实验台、通风柜、仪器、柜体、椅子、推车、1名行人 |
| `complex` | 24×16 m，384㎡ | 三个实验区、台柜与通道、3名行人 |
| `305` | 前侧净长约22.25 m，主体净深8.15 m；走廊净宽约2.95 m | 三扇玻璃双开门、门间观察窗、实测实验台及多类仪器；补全左侧缺扫台面 |

![复杂实验室仿真场景](../../../docs/images/lab-complex.png)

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

去掉 `gui:=true` 则只开RViz。等待定位和导航激活后，在RViz用 **2D Goal Pose** 拖出目标位置与朝向；仅展示当前路线。结束按Ctrl+C，等待报告输出后再切换场景。MuJoCo窗口按 **F** 跟随机器人、**O** 俯瞰，滚轮缩放；切换视角不改变墙壁材质。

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

建图默认不加入行人。保持建图进程运行直到保存成功，再按Ctrl+C退出；然后启动相同场景的导航，后端可任选。文件位于 `maps/simulation_normal/`、`maps/simulation_complex/`、`maps/simulation_305/`，每个场景只存一份，与实机分开。SLAM坐标起点约 `(0, 0)`，以RViz为准。

新建图保存时也记录供评价使用的固定真值坐标转换，真值不参与导航。旧地图无参考时需重建才能核验真实到达误差，原理见[真值评价](../../../设计原理.md#7-仿真与评价)。

## 标定点与障碍操作

先启动导航，在另一终端执行：

```bash
bash scripts/start.sh points --simulation capture home
bash scripts/start.sh points --simulation teach bench_a
# teach后用RViz的Mark Station选位置、拖朝向
bash scripts/start.sh points --simulation go bench_a home --repeat 3
```

这会“实验台→出发点”重复3轮，失败停止。标定点细节见[主README](../../../README.md#5-保存和使用标定点)。不要同时用RViz或另一个客户端发送目标。

移动当前仿真中的障碍，x/y为场景世界坐标（米），不一定与SLAM地图坐标重合：

```bash
bash scripts/start.sh simulation obstacle person_1 5 3
bash scripts/start.sh simulation obstacle chair 5 4
bash scripts/start.sh simulation obstacle cart 7 3
# 仅305场景：手动移动模拟移动机器人
bash scripts/start.sh simulation obstacle mobile_robot 6 3
```

普通场景只有 `person_1`，复杂场景还有 `person_2`、`person_3`；305有 `person_1`（圆柱）和 `mobile_robot`（矮长方体），两者均在全图可通行区域随机移动。移动已建入静态地图的家具不会自动修改地图，改变场景结构后需重建。

## 305实测布局实验室

布局来自 `maps/305/305.pcd`，由 `config/scenes/305.yaml` 定义。三扇向室内开启的玻璃双开门及门间观察窗位于走廊侧长墙；实验台、自动化工位和仪器按可见包围尺寸放置，左侧两台之间的过道垂直于门墙。天花、框架及缺扫部分按测量补建，具体设备型号仅作参考。预览图隐藏天花以便查看室内；走廊外侧墙仅在三维观察窗口中透明，雷达扫描和物理碰撞仍是实体墙；实验室分隔墙保持不透明，玻璃门窗保留透明材质。高处六边形装饰不建模。原扫描中的三处移动机器人和用户确认空地的低位回波已移除。

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true
# 或退出后换Gazebo
bash scripts/start.sh simulation backend:=gazebo scene:=305 gui:=true
```

三扇门默认在导航启动时各自随机开启或关闭，整轮保持不变，两后端共用实际门叶的显示、雷达和碰撞几何。可以全部关闭；这种情况下实验室与走廊可能不连通。启动终端、评价报告与缓存 `simulation.json` 保存本轮状态和种子。

```bash
# 本机、项目根目录；只驱动仿真，Ctrl+C停止
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true door_seed:=17
# 重现全开布局；也可改为doors:=closed全关
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true doors:=open
```

`doors:=auto` 为默认值：导航随机，建图和仅步态模式全开；`doors:=random` 显式随机。`door_seed:=random` 每轮生成新种子，指定整数则复现该组合，与行人、传感器种子独立。建图只支持全开，保持门洞可测绘。导航仍加载已保存的全开SLAM地图，关闭门的占据由实时点云加入；不会改写地图或标定点。随机状态只是初始场景变化，不会自动开门，也没有运行中开关门控制。

305导航默认加入两个简单动态障碍，两后端共用同样的显示、雷达和碰撞几何，不加载人物网格或动画：

| 名称 | 位置与形状 | 测试尺寸 |
|---|---|---|
| `person_1` | 橙色圆柱，模拟行人 | 直径0.48 m、高1.70 m |
| `mobile_robot` | 蓝色矮长方体，模拟移动机器人 | 长0.60 m、宽0.45 m、高0.55 m |

尺寸是动态避障测试包络，不代表某个实物的精确测量。关闭门将区域隔开时，两者各自在起点所属的连通区域选择目标；三扇门全关也不会要求它们跨门通行或终止仿真。两者都从全图可通行空地随机选择目的地，可通过本轮开启的门往返实验室与走廊，不按类别划分活动区域；保留平滑起步、转向、停留和靠近G1时的让行。建图默认不加入这些动态障碍，无需重建现有静态地图。

```bash
# 相同种子复现行人去向；换一个整数可换随机路线，不改变传感器种子
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true pedestrian_seed:=17
```

默认读取 `maps/simulation_305/` 的传感器SLAM地图，两个后端共用。没有有效地图或修改了布局时，按[手动建图](#建图与保存)流程加 `scene:=305`。仅需要检查几何先验时显式加 `map_source:=scene`，不把它当作SLAM结果。

`bash scripts/start.sh simulation scan` 用扫描原件重新导出**实机305地图**到 `maps/305/`，不下载处理环境，不把扫描碎块导入仿真。换电脑使用仿真只需布局、共享地图与步态/仪器资源；只有重新处理扫描时才需要复制148 MiB原始PCD。地图转换、清理区域和实际导航用法见[305目录](../../../maps/305/README.md)。

MuJoCo三维窗口和RViz目标均为30帧；实际帧率受电脑负载影响。终端每10秒显示`MuJoCo 实时倍率`：`1.00×`表示实时，`0.50×`表示仿真1秒需要现实2秒。只检查导航时可加 `gui:=false rviz:=false` 关闭显示。报告分别列出仿真用时与现实等待时间。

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
| `pedestrians:=auto` | 默认：导航中移动动态障碍，建图中不加入；305包含模拟行人和移动机器人 |
| `pedestrians:=false` | 导航中动态障碍留在原地，建图中不加入 |
| `pedestrian_seed:=42` | 305动态障碍随机种子；相同值可复现去向，换整数改变路线 |
| `pedestrian_behavior:=crossing` | 动态障碍不主动让行的压力测试，默认 `yielding` |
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

`basic` 测基础到达，`workstations` 测靠近工位，`patrol` 测跨区域巡检；Gazebo也支持。每点墙钟上限180秒，Action失败会结束序列。MuJoCo接触会将当前目标记为碰撞失败，同时继续物理和导航以观察退出；后来到达仍保留失败记录。跌倒或物理状态异常终止仿真，Gazebo接触后结束试验。序列完成与报告中的碰撞/精度结果分别核对。SLAM地图上的反复到点测试应使用标定点命令。

## 与实机的对应及资源

| 项目 | 相同部分 | 仿真差异 |
|---|---|---|
| 导航 | 规划器、轮廓、容差、速度平滑及最终保护使用同一配置生成器 | 输出给仿真执行器，不使用实机SDK |
| 建图定位 | 默认FAST-LIO、RTAB-Map、GICP及同源过滤、外参 | 模拟雷达/IMU，独立仿真地图 |
| 雷达安装与回波 | MuJoCo按实机标定安装在头部高度，随躯干和腰部关节运动；使用同一自身回波及地面过滤 | 规则射线、固定反射值，不模拟真实极弱回波、玻璃和多径；Gazebo腰部固定 |
| 行走 | 接收相同安全速度 | Gazebo刚体底座；MuJoCo关节策略、PD力矩及接触动力学 |
| 到达评价 | 同一目标与到达标准 | 仿真额外有独立真值；Gazebo只检测底座碰撞，MuJoCo检测关节机器人碰撞 |
| 通信 | ROS2接口 | 仿真为域84、仅本机，不连接PC2与机器人 |

启动检查算法配置差异，记录到缓存中的 `configuration_check.json`。模型近似及配置核对范围见[设计原理](../../../设计原理.md#仿真模型与资源约束)。仿真成功不能替代实机验证。

Gazebo自动合并同一物体内材质相同的不透明方盒表面，减少雷达和窗口的渲染开销，保留尺寸、碰撞体及原始仪器网格。生成的OBJ位于本次缓存的 `rendering/`；无需重新建图或增加启动参数。

Gazebo窗口与RViz目标30 FPS。整套仿真内存最多5 GiB；Gazebo的CPU预算最多8核，MuJoCo最多6核，实际使用量取决于负载和可用核心。导出最多2 GiB，并为桌面预留内存。不足时会拒绝启动。复杂场景卡顿时先去掉 `gui:=true`、关闭其他大内存程序；`rviz:=false` 不会停掉Gazebo雷达所需的渲染。

混合显卡电脑检测到已加载的NVIDIA驱动时，仿真三维进程和RViz优先使用独显；无独显则使用系统默认。只影响本次程序，不切换桌面。若需手动使用系统显卡，可在命令前加 `__NV_PRIME_RENDER_OFFLOAD=0`。大型详细场景可能慢于真实时间，测试脚本的墙钟超时与导航失败需区分；建议优先用MuJoCo测试关节步态。

| 保存位置 | 内容 |
|---|---|
| `maps/simulation_<scene>/` | 每个场景一份共享SLAM地图、元数据及标定点 |
| `logs/evaluation/` | 日常测试报告，见[评价说明](../../../logs/evaluation/README.md) |
| `logs/development/` | 改代码期间的复测、截图、编译及重建记录 |
| `~/.cache/g1_nav/simulation/` | 本次场景、配置、运行状态；MuJoCo结束状态快照 |
| `~/.cache/g1_nav/locomotion/` / `lab_assets/` | MuJoCo环境与策略 / 仪器模型和许可 |

## 场景源文件

三个场景的布局均在[config/scenes](../../../config/scenes/README.md)，Gazebo与MuJoCo使用同一份配置：

| 场景 | 布局配置 |
|---|---|
| 普通实验室 | [normal.yaml](../../../config/scenes/normal.yaml) |
| 复杂实验室 | [complex.yaml](../../../config/scenes/complex.yaml) |
| 305实验室 | [305.yaml](../../../config/scenes/305.yaml) |

尺寸、起点、工位和动态障碍设置均在对应YAML；共用模型和运行算法在下列代码中。

## 文件索引

| 位置 | 职责 |
|---|---|
| [simulation.launch.py](../bringup/simulation.launch.py) | 后端、任务与进程启动 |
| [prepare.py](prepare.py) | 组织场景、模型、地图和运行配置的准备 |
| [robot.py](robot.py) | G1模型、雷达、IMU与采样频率 |
| [maps.py](maps.py) | 场景碰撞投影、二维图、三维先验图和几何校验 |
| [scenes/](scenes/README.md) | 场景读取、公共物体、305建模和动态障碍 |
| [assets/](assets/README.md) | 仪器素材及策略清单 |
| [bridge.py](bridge.py) | Gazebo传感器适配、手动控制、地图保存及障碍操作 |
| [tasks.py](tasks.py) | 自动目标序列与测试任务 |
| [truth_reference.py](truth_reference.py) | 供评价使用的仿真世界与SLAM地图坐标对应 |
| [rendering/](rendering/README.md) | 图形环境和305走廊观察视图 |
| [backends/](backends/README.md) | MuJoCo策略和动力学 |
| [import_scan.py](../mapping/import_scan.py) | 原始扫描清理与305实测地图导出 |
| [gazebo_visuals.cpp](../../g1_navigation/src/simulation/gazebo_visuals.cpp) | Gazebo外观更新 |

离线检查使用 `bash scripts/start.sh test`，结果保存到logs/development。运行命令和停止方式见上文；修改布局后重新启动仿真，不直接编辑缓存文件。
