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

## 导航

两种后端都支持 **12×10 m普通实验室（120㎡、1名行人）**和 **24×16 m复杂实验室（384㎡、三个实验区、3名行人）**。选择一条命令：

```bash
# Gazebo普通 / 复杂实验室
bash scripts/start.sh simulation scene:=normal
bash scripts/start.sh simulation scene:=complex

# MuJoCo普通 / 复杂实验室
bash scripts/start.sh simulation backend:=mujoco scene:=normal
bash scripts/start.sh simulation backend:=mujoco scene:=complex
```

默认只打开RViz。等待定位和导航激活，用 **2D Goal Pose** 拖出目标位置和朝向；先验地图下出生点约为 `(2, 2)`。绿色 `/plan` 是全局路径，红色 `/transformed_global_plan` 是局部参考，均不等于实际走过的轨迹。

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
| `pedestrians:=false` | 导航中行人留在原地；建图中不加入行人 |
| `pedestrian_behavior:=crossing` | 行人不主动让行的压力测试 |
| `localization:=ground_truth` | 真值定位，仅调试规划与控制，不能验证定位算法 |
| `map_source:=slam` | 使用本后端、本场景已保存的SLAM地图 |

默认 `yielding` 行人按既定路线移动，距机器人约75 cm且迎面走近时让行。行人位置真值只用于人物移动，不提供给导航。可在另一终端挪动障碍：

```bash
bash scripts/start.sh simulation obstacle person_1 5 3
bash scripts/start.sh simulation obstacle chair 5 4
```

## 真实关节步态（MuJoCo）

导航速度由原有保护批准后送入步态策略：

```text
安全速度 → 50 Hz ONNX策略 → 29关节目标 → 1000 Hz PD力矩
                                            ↓
                                 重力、足底接触、机身与关节运动
```

双肩、肘、腕及腿部由策略控制。三维窗口在独立进程中渲染物理状态快照，避免渲染等待阻塞传感器和控制。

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

默认导航使用场景几何先验地图，不是SLAM结果。要测试建图链，先选择后端和场景，例如：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=complex task:=mapping pedestrians:=false
```

该模式运行FAST-LIO、里程计转换、RTAB-Map。另一终端短时移动、保存：

```bash
bash scripts/start.sh simulation drive 0.20 0 0 5
bash scripts/start.sh simulation drive 0 0 0.20 5
bash scripts/start.sh simulation save
```

保持建图运行直到保存成功。输出为 `maps/gazebo_normal/`、`maps/gazebo_complex/`、`maps/mujoco_normal/` 或 `maps/mujoco_complex/`，与实机地图分开。

退出建图后，用相同后端和场景加载保存的地图：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=complex map_source:=slam
```

SLAM地图的起始导航坐标约为 `(0, 0)`，与先验地图不同，请以RViz为准。保存会核对场景签名和地图文件，防止混用不同场景。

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

默认定位仅在启动时使用出生点初值，之后依靠模拟传感器匹配；不持续注入真值。先验PCD由静态场景表面生成，二维图读取项目静态高度与分辨率，但不执行SLAM导出的多帧观测筛选。

GICP地图/扫描使用与实机同源的5/10 cm体素，并在完成初始匹配后缩小对应点搜索范围，避免薄墙表面被粗体素平均以及远处无关表面拉偏定位。仿真物理位置始终由 `/simulation/odometry` 单独提供，只供评价；先验地图下可在报告比较真值轨迹、终点误差与定位偏差。SLAM地图没有独立世界坐标对齐时，位置真值误差留空。

雷达由256×16规则射线、50 Hz子扫描组成10 Hz完整帧，约20万射线/秒。它不能完整复现MID-360非重复扫描、材质响应、逐点时序和实机振动。测距1 cm、陀螺仪0.001 rad/s、加速度0.01 m/s²噪声是建模假设。MuJoCo的胶囊碰撞体、足底摩擦和策略也与实机有差异；仿真通过不能代替实机搬运稳定性验证。

## 资源与文件

RViz目标30 FPS。运行入口限制整套仿真最多5 GiB内存、4个逻辑CPU，地图导出最多2 GiB、2个逻辑CPU，并为桌面预留可用内存；额度不足时拒绝启动。算力不足仍会使仿真慢于实时，配置频率不等于墙钟实测频率。

缓存位于 `~/.cache/g1_nav/simulation/`，每次运行的 `configuration_check.json` 记录配置来源和差异。评价结果保存到项目 `logs/evaluation/`，停止后打开 `report.html`。资源限额不涵盖所有显卡驱动故障，复杂场景优先关闭额外三维窗口。

离线检查：

```bash
python3 -m unittest discover -s simulation -p 'test_*.py'
```

| 文件 | 职责 |
|---|---|
| `lab_scene.py` / `lab.sdf` | 布局、物体、人物与基础世界 |
| `prepare.py` | 场景、先验地图、仿真运行配置 |
| `navigation.launch.py` | 后端选择和进程启动 |
| `bridge.py` | 传感器适配、关节反馈转发、手动控制与保存 |
| `gazebo_visuals.cpp` | Gazebo外观姿态 |
| `pedestrians.py` | 行人移动及让行 |
| `locomotion.py` / `policy_assets.json` | 策略资产、独立环境、MuJoCo模型 |
| `mujoco_bridge.py` | 力矩、动力学传感器和ROS接口 |
