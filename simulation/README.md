# 导航与关节步态仿真

无需连接G1。Gazebo与MuJoCo共用实验室布局、导航配置和速度保护；每次只运行一套仿真。实机部署见 [项目README](../README.md)。

## 环境准备

先完成主README中的ROS依赖与工作空间编译。

**Gazebo Fortress**：在编译前安装；若安装在编译之后，重新编译项目以生成外观插件。

```bash
sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6-dev
```

**MuJoCo**：安装图形运行库和独立Python依赖、策略资产。

```bash
sudo apt install libglfw3 libgl1 libgomp1
bash scripts/start.sh simulation setup
```

MuJoCo依赖位于 `~/.cache/g1_nav/locomotion/`，不安装到PC2。资产使用固定版本和SHA256校验，来源见 [policy_assets.json](policy_assets.json)。

**化学实验室模型（两种后端共用）：**

```bash
bash scripts/start.sh simulation assets
```

选取 [ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets) 的 Esco 通风柜、METTLER TOLEDO 分析天平和 IKA 磁力搅拌器，使用固定数据版本与SHA256校验。只下载选中的GLB/URDF及许可，约3.2 MiB；trimesh转换工具安装在独立缓存环境，不修改ROS、PC2或步态策略环境。启动仿真不下载文件。

模型与派生网格采用 **CC BY-NC 4.0**，仅适用于该许可允许的非商业用途；原作者、许可、修改说明保存在 `~/.cache/g1_nav/lab_assets/converted/`。本项目只接入外观和原始基础碰撞代理，不运行上游的化学反应、仪器按钮或液体模型。几何尺寸来自其公开模型，并非经过本机实物标定。清单见 [lab_assets.json](lab_assets.json)。

## 导航

两种后端都支持 **12×10 m普通实验室（120㎡、1名行人）**和 **24×16 m复杂实验室（384㎡、三个实验区、3名行人）**。默认加载自己保存的SLAM地图；首次使用或场景变化后先按[仿真建图](#仿真建图)保存。然后选择一条命令：

```bash
# Gazebo普通 / 复杂实验室
bash scripts/start.sh simulation scene:=normal
bash scripts/start.sh simulation scene:=complex

# MuJoCo普通 / 复杂实验室
bash scripts/start.sh simulation backend:=mujoco scene:=normal
bash scripts/start.sh simulation backend:=mujoco scene:=complex
```

默认只打开RViz。等待定位和导航激活，用 **2D Goal Pose** 拖出目标位置和朝向；SLAM地图起点约为 `(0, 0)`，以RViz显示为准。蓝线是当前全局路径，橙红线是局部参考；不展示已走路线。

启动时自动确认一次已知起点，接收成功后停止发送，后续由雷达与里程计持续定位。初始化消息丢失会重试并去重，不会反复重置位置；搬动机器人后可用RViz的 **2D Pose Estimate** 重新指定初值。旧地图本身的几何偏差仍需通过建图质量检查处理。

普通与复杂场景都可以额外打开三维窗口。例如MuJoCo：

```bash
# 普通实验室，同时打开MuJoCo窗口和RViz
bash scripts/start.sh simulation backend:=mujoco scene:=normal gui:=true

# 复杂实验室，同时打开MuJoCo窗口和RViz
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

按 **Ctrl+C** 退出，再切换场景。大场景建议先只开RViz。可选参数：

| 参数 | 作用 |
|---|---|
| `rviz:=false` | 关闭RViz；Gazebo的GPU雷达仍需渲染资源 |
| `gui:=true` | 打开对应后端的三维窗口 |
| `duration:=90` | 90个墙钟秒后结束；0不限时 |
| `evaluation:=false` | 不记录导航评价 |
| `pedestrians:=auto` | 默认：导航中移动行人，建图中不加入行人；可显式设true/false |
| `pedestrians:=false` | 导航中行人留在原地；建图中不加入行人 |
| `pedestrian_behavior:=crossing` | 行人不主动让行的压力测试 |
| `localization:=ground_truth` | 仅配合显式 `map_source:=scene` 调试规划控制；不能验证定位算法 |
| `map_source:=slam` | 默认：使用本后端、本场景传感器建出的地图；缺失则提示建图 |
| `map_source:=scene` | 显式几何先验对照；从静态几何投影，不能验证建图质量 |
| `assets:=auto` | 默认：已安装则加载ChemLab仪器，否则使用内置简化仪器 |
| `assets:=chemlab` | 必须加载已安装的ChemLab模型，缺失或校验失败时提示修复 |
| `assets:=builtin` | 仅使用内置复合家具与简化仪器，便于轻量对照 |
| `test:=basic / workstations / patrol` | 仅几何先验模式：基础、工位、跨区域固定坐标序列 |

默认 `yielding` 行人按既定路线移动，距机器人约75 cm且迎面走近时让行。行人位置真值只用于人物移动，不提供给导航。可在另一终端挪动障碍：

```bash
bash scripts/start.sh simulation obstacle person_1 5 3
bash scripts/start.sh simulation obstacle chair 5 4
bash scripts/start.sh simulation obstacle cart 7 3
```

实验台由台面、柜体和下部空间组成；椅子有座面、椅背及四条腿；推车有两层板、立柱和轮子。内置标线仅用于显示，不作为障碍。默认地图来自雷达与IMU，经FAST-LIO、RTAB-Map、实机同源的多帧导出器生成；静止的椅子、推车也可能被建入地图。改变场景结构或切换仪器模型集后，旧仿真SLAM地图需要重新建图；实机地图不受影响。

## 固定目标复测

先启动当前后端、场景的导航，再在另一终端保存地图上的点：

```bash
bash scripts/start.sh points --simulation teach bench_a  # 然后在RViz用Mark Station拖出位置和朝向
bash scripts/start.sh points --simulation capture home   # 保存当前停稳位置与朝向
bash scripts/start.sh points --simulation list
bash scripts/start.sh points --simulation go bench_a home --repeat 3
```

每个目标完成后再发下一个，默认停留2秒；任一点失败即结束。按Ctrl+C取消序列自己的目标，不取消其他客户端的目标。点名和轮次进入导航评价报告。地图变化后旧标定点失效，需备份并重标。这些命令与实机相同，仅多 `--simulation`。

## 几何先验对照试验

以下为可选诊断模式，**不是默认传感器建图流程**。固定模板坐标属于几何世界，不能直接套到SLAM地图，故必须显式指定 `map_source:=scene`：

```bash
# 普通场景，自动测试基础到达；可加 gui:=true 看三维窗口
bash scripts/start.sh simulation backend:=mujoco scene:=normal map_source:=scene test:=basic

# 384㎡场景，自动测试工位靠近
bash scripts/start.sh simulation backend:=mujoco scene:=complex map_source:=scene test:=workstations

# Gazebo同样支持
bash scripts/start.sh simulation backend:=gazebo scene:=normal map_source:=scene test:=basic

# 已打开一套导航后，在另一终端执行一次序列；不会另开仿真
bash scripts/start.sh simulation route workstations
```

自动序列等待定位和Nav2激活后，通过与RViz相同的目标话题发送目标。全程只使用已有导航控制；已有目标在执行时拒绝抢占。手动运行 `route` 时按Ctrl+C会取消该序列自己的活动目标。不要同时在RViz另发目标。

预设操作台目标位于台面前约0.75～0.8 m，并指定面向台面的朝向，用于测试靠近与停稳，不包含机械臂操作。`patrol` 检查绕台及穿过实验区门洞。目标序列和几何固定，便于前后对照；不是逐帧完全相同的回放。MuJoCo传感器噪声使用种子42，Gazebo噪声仍由引擎生成。

每个测试目标墙钟上限180秒，仅作为自动试验的结束条件，不修改导航本身的等待策略。未完成会取消该测试目标，并在摘要中说明；原始Action状态保留。接触行人、椅子或设备会终止仿真并报告碰撞；Gazebo仅检查其刚体底座碰撞体，MuJoCo检查关节机器人碰撞体。序列完成不等于真实精度达标，仍应查看评价报告的真值误差。

## 真实关节步态（MuJoCo）

导航速度由原有保护批准后送入步态策略：

```text
安全速度 → 50 Hz ONNX策略 → 29关节目标 → 1000 Hz PD力矩
                                            ↓
                                 重力、足底接触、机身与关节运动
```

双肩、肘、腕及腿部由策略控制。三维窗口在独立进程中渲染物理状态快照，避免渲染等待阻塞传感器和控制。

三维窗口默认跟随机器人，可按 **F** 切换跟随、**O** 切换全景；滚轮调整距离。跟随视角中的墙体半透明，便于看清机器人；全景恢复完整墙体。这些改变只发生在独立渲染进程中。碰撞代理只在渲染器中隐藏，物理和雷达检测保留。MuJoCo现在显示同一SDF中的家具颜色、仪器网格和标线，独立显示不会改变导航坐标。退出时在本次运行缓存保存 `final_state.npz` 原生状态快照，便于核对实际最终姿态与接触，不回灌给导航。

只测试步态，不启动雷达、定位与避障导航：

```bash
bash scripts/start.sh simulation backend:=mujoco task:=walking gui:=true
```

等待站稳后，在另一终端短时控制。参数依次为前向m/s、横向m/s、转向rad/s、持续秒数；此模式需自行检查前方空间。

```bash
bash scripts/start.sh simulation drive 0.20 0 0 5
bash scripts/start.sh simulation drive 0 0.10 0 3
bash scripts/start.sh simulation drive -0.10 0 0 3
```

指令到期后发零，策略继续维持站立。导航期间由Nav2提供速度，不同时发送手动指令。

策略使用 [宇树公开G1-29DOF速度策略](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/1425b15f73bd4095f0df53709d7c389c3eb9e790/deploy/robots/g1/config/policy/velocity/v0)，关节映射、动作缩放、增益及动力学参数与部署资产配套。低速时步态相位观测连续减小，零速度对应站立；策略权重不变。模型不含灵巧手手指，不等于实机闭源步态。行人接触、跌倒或状态异常会结束仿真，不自动扶正。

## 仿真建图

默认导航使用本后端、本场景保存的SLAM地图。首次先建图，采用与实机相同的配置生成器、FAST-LIO、RTAB-Map和地图导出器。例如：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=complex task:=mapping
```

建图默认不生成行人，避免将人固化到地图；导航默认恢复移动行人。另一终端短时移动、保存：

```bash
bash scripts/start.sh simulation drive 0.20 0 0 5
bash scripts/start.sh simulation drive 0 0 0.20 5
# 以上仅为操作示例，需要继续覆盖各个区域，观察点云并补扫
bash scripts/start.sh simulation save
```

保持建图运行直到保存成功。输出为 `maps/gazebo_normal/`、`maps/gazebo_complex/`、`maps/mujoco_normal/` 或 `maps/mujoco_complex/`，与实机地图分开。

退出建图后，用相同后端和场景加载保存的地图：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=complex
```

SLAM地图的起始导航坐标约为 `(0, 0)`，与先验地图不同，请以RViz为准。保存会核对场景签名和地图文件，防止混用不同场景。缺少有效地图会停止并提示建图，不生成几何图替代，也不向里程计或建图输入世界真值。

### SLAM地图的真值评价

新建图时自动记录前几个RTAB-Map关键帧对应时刻的物理引擎位姿，保存时用同一关键帧的优化地图位姿建立固定的三维坐标转换，写入 `simulation.json`。只允许时间上有前后真值采样、间隔不超过60 ms的配对，保存时还会核对数据库时间戳和早期参考的一致性。转换固定后不再拟合导航轨迹，因此之后的定位偏差仍会显示出来。

该转换仅由评价进程读取，不发布给定位、规划或控制，也不改变建出的地图。正常导航结束后，报告可比较定位估计误差与真实到达误差。**旧地图没有记录独立参考，需要重新建图保存，才能启用此类真值核验**；缺少参考的旧报告只显示有依据的数据，隐藏无数据的真值提示和空表格。

## 与实机相同和不同的部分

| 项目 | Gazebo | MuJoCo |
|---|---|---|
| 规划、轮廓、速度平滑、到达容差、最终保护 | 读取同一参数生成器 | 读取同一参数生成器 |
| 默认里程计 / 定位 / 建图 | FAST-LIO / GICP / RTAB-Map | FAST-LIO / GICP / RTAB-Map |
| 雷达 | GPU规则射线 | CPU规则射线 |
| 雷达安装外参与障碍过滤 | 读取项目硬件配置 | 读取项目硬件配置 |
| IMU | 动力学数据，200 Hz | 动力学传感器，200 Hz |
| 行走 | 刚体底座，关节为显示运动 | 29关节策略、PD力矩和接触动力学 |
| 物理 / 关节数据 | 200 Hz / 显示25 Hz | 1000 Hz / 反馈50 Hz |
| 自身回波 | GPU雷达排除自身显示网格 | 保留身体回波，使用关节TF过滤；光心所在头壳不参与射线遮挡 |
| 通信与地图 | 域84、仅本机、独立仿真地图 | 域84、仅本机、独立仿真地图 |

启动时从同一份 `hardware.yaml` 分别生成实机参考与仿真运行配置，逐项核对Nav2、FAST-LIO、GICP和RTAB-Map，差异超出仿真时钟与地图路径就拒绝启动。雷达外参、障碍过滤和自身过滤也改用同一个启动参数函数。MuJoCo策略不支持的速度范围会明确报错，不再静默降低仿真上限。通信隔离、射线模型、物理引擎和步态执行器仍属于仿真差异，不代表与实体SDK动力学相同。

默认使用SLAM地图起点初值，之后依靠模拟传感器匹配，不持续注入真值。二维地图按实机配置筛选离地高度、地面与多帧障碍证据，三维PCD也来自关键帧扫描。只有显式 `map_source:=scene` 时才由静态场景表面生成PCD、按配置高度投影二维先验。

GICP地图/扫描使用与实机同源的5/10 cm体素，并在完成初始匹配后缩小对应点搜索范围，避免薄墙表面被粗体素平均以及远处无关表面拉偏定位。仿真物理位置始终由 `/simulation/odometry` 单独提供，只供评价；先验地图下可在报告比较真值轨迹、终点误差与定位偏差。SLAM地图没有独立世界坐标对齐时，位置真值误差留空。

雷达由256×16规则射线、50 Hz子扫描组成10 Hz完整帧，约20万射线/秒。它不能完整复现MID-360非重复扫描、材质响应、逐点时序和实机振动。测距1 cm、陀螺仪0.001 rad/s、加速度0.01 m/s²噪声是建模假设。MuJoCo的胶囊碰撞体、足底摩擦和策略也与实机有差异；仿真通过不能代替实机搬运稳定性验证。

## 资源与文件

RViz目标30 FPS。运行入口限制整套仿真最多5 GiB内存、4个逻辑CPU，地图导出最多2 GiB、2个逻辑CPU，并为桌面预留可用内存；额度不足时拒绝启动。算力不足仍会使仿真慢于实时，配置频率不等于墙钟实测频率。

缓存位于 `~/.cache/g1_nav/simulation/`，每次运行的 `configuration_check.json` 记录配置来源、逐项算法核对结果和明确差异。评价结果保存到项目 `logs/evaluation/`，停止后打开 `report.html`。资源限额不涵盖所有显卡驱动故障，复杂场景优先关闭额外三维窗口。

离线检查：

```bash
python3 -m unittest discover -s simulation -p 'test_*.py'
```

| 文件 | 职责 |
|---|---|
| `lab_scene.py` / `lab.sdf` | 布局、物体、人物与基础世界 |
| `lab_assets.py` / `lab_assets.json` | 固定版本化学仪器下载、校验和一次性转换 |
| `scenarios.py` | 固定目标序列、启动等待和本轮测试摘要 |
| `prepare.py` | 场景、先验地图、仿真运行配置 |
| `navigation.launch.py` | 后端选择和进程启动 |
| `bridge.py` | 传感器适配、关节反馈转发、手动控制与保存 |
| `gazebo_visuals.cpp` | Gazebo外观姿态 |
| `pedestrians.py` | 行人移动及让行 |
| `locomotion.py` / `policy_assets.json` | 策略资产、独立环境、MuJoCo模型 |
| `mujoco_bridge.py` | 力矩、动力学传感器和ROS接口 |

## 参考与范围

- [ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)：直接复用3种仪器网格和URDF碰撞代理；保留原始米制、Z向上坐标，不任意缩放。
- [Chemistry3D](https://github.com/huangyan28/Chemistry3D)：参考化学操作区、实验台和仪器组织方式；本项目继续使用Gazebo/MuJoCo导航链。
- [Gazebo原生Contact示例](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/examples/worlds/contact_sensor.sdf)：使用现成接触系统和ROS桥接记录底座碰撞。
- [trimesh](https://trimesh.org/)：加载GLB、应用节点变换、按颜色合并网格并导出，避免重写模型格式解析。

实验台、推车和建筑布局为本项目的轻量场景设计；模型增加了形状与遮挡复杂度，仍不等同于真实实验室的反射、透明材质、地面摩擦或闭源实机步态。
