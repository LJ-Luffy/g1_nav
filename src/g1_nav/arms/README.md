# 工位动作测试

用于测试 G1 空手动作时的机身表现。实机 demo 是按需启动的独立进程：点击或命令启动后读取关节状态、准备轨迹并执行，结束后归还上肢控制权、关闭反馈订阅并退出。导航本身不启动 demo；两者可以同时运行。报告记录动作开始前及过程中的倾角和位移。

前伸、接近、搬运和收臂段使用连续过渡。双手交接时，左手在右手送出途中先接近，右手到位后保持，等左手完成接取。点样的平移和升降在高处衔接，在点样位置短暂停留。仿真与实机使用同一份动作轨迹和 `config/arms.yaml` 参数。

| 动作名 | 动作 |
|---|---|
| `single_reach` | 右臂前伸、保持、收臂 |
| `dual_reach` | 双臂前伸、保持、收臂 |
| `wrist_sweep` | 右臂前伸，右腕横移后收臂 |
| `tube_transfer` | 右手空载演练取管、搬运、放管、收臂 |
| `dual_grasp` | 双掌靠近箱体两侧，同时合拢、抬升、搬到放置位、松开和收臂 |
| `hand_over` | 右手把物件送到身前，左手接近并接过，右手撤开，左手把物件移出 |
| `pipette` | 左手保持托盘姿势，右手依次对准各点、下探、短暂停留和垂直抬起 |

## 仿真

在**自己的电脑、项目根目录 `~/g1_nav`**执行。首次运行先安装 [MuJoCo 场景资源](../simulation/README.md#依赖与可选模型)和 GR00T 权重。

```bash
bash scripts/start.sh simulation setup --controller gr00t_decoupled
bash scripts/start.sh simulation scene:=305 locomotion:=gr00t_decoupled gui:=true
```

保持启动终端运行。需要前往特定工位时，可用 RViz、网页或点位命令发送目标。在**同一电脑的另一终端、项目根目录**执行。

```bash
bash scripts/start.sh arm-demo --simulation run single_reach
bash scripts/start.sh arm-demo --simulation status
bash scripts/start.sh arm-demo --simulation stop
```

也可用 `bash scripts/start.sh web --simulation` 开启网页。在导航控制页下方的「地图与设置」选择「工位动作 · GR00T」后启动仿真。在「工位动作测试」选择动作，点「开始测试」。[网页说明](../web/README.md)

## 实机

G1 使用 29 自由度模型，进入原厂常规运控（FSM 500/501）。选有伸臂空间的位置，独立 demo 通过 `arm_sdk` 驱动双臂并保持起始腰姿，腿部由原厂运控控制。可以原地执行，也可以与导航同时执行。[PC2 启动导航](../../../docs/G1_PC2用户使用.md#3-启动导航)

在**PC2 的 `g1-nav` 容器，`/home/unitree/g1_nav`**执行：

```bash
bash scripts/start.sh arm-demo run single_reach
bash scripts/start.sh arm-demo status
bash scripts/start.sh arm-demo stop
```

网页使用同一组动作和按钮。终端运行动作时按 `Ctrl+C`，或用 `stop`／网页「停止测试」，会收臂并交还控制。收臂到位后默认保持 0.25 秒，再用 2 秒逐步交还腰和双臂。交还完成后测试进程退出，导航可一直运行。要结束整轮导航，使用原启动终端或网页的结束按钮。

## 试管取放演练

在网页「工位动作测试」选择「试管取放演练」，或在本机仿真项目根目录执行下列命令。实机终端去掉 `--simulation`。

```bash
bash scripts/start.sh arm-demo --simulation run tube_transfer
```

305 仿真可到中岛西侧演练。在网页目标输入 `X = 0.735 m`、`Y = 2.683 m`、`朝向 = 0°`，到站停稳后再开始动作。

动作先在桌外抬手，平移到取管位上方后下探停留，再沿弧线提起、横移和放下。放置位短暂停留后抬手退出桌沿并收臂。`tube_transfer` 下的 `pick_xyz`、`place_xyz` 单位为米，以动作开始时的躯干原点为基准，X 向前、Y 向左、Z 竖直向上。同台面取放用相同 Z。`lift_m` 是抬高量，`approach_m` 是抬高之后平移进出的距离，`palm_roll_deg` 是握持时手掌绕前向轴的角度。先用空台面和对应站位确定取放点。报告中的右手跟踪误差是相对躯干的虚拟握持点误差。

## 双臂与移液演练

三套动作均为空载演练。可以原地测试，也可以在 305 仿真走到中岛西侧的开阔台面前。在网页输入 `X = 0.705 m`、`Y = 2.323 m`、`朝向 = 0°`。到站在「工位动作测试」选动作，或在本机项目根目录执行其中一条。实机终端去掉 `--simulation`。

```bash
bash scripts/start.sh arm-demo --simulation run dual_grasp
bash scripts/start.sh arm-demo --simulation run hand_over
bash scripts/start.sh arm-demo --simulation run pipette
```

| 配置段 | 可调整的量 |
|---|---|
| `dual_grasp` | `pick_xyz`、`place_xyz` 是箱体中心的取放点，`width_m` 是夹抱时的两手间距，`lift_m` 是抬高量 |
| `hand_over` | `center_xyz` 是两手之间的交接中心，`grip_spacing_m` 是交接时两手握持点的距离 |
| `pipette` | `points_xyz` 依次列出点样位置。默认三点，`lift_m` 是移到下一点前抬起的高度 |

坐标沿起始躯干的水平前向、左向和竖直上向填写，单位为米。停止测试时沿已求解的轨迹收臂。点样手正在抬起时，先完成抬升再退出。[动作配置](../../../config/arms.yaml)

## 参数与报告

手部位置跟踪误差由实测关节角和目标关节角分别计算，左右手分开显示，单位为 mm；P95 表示 95% 的动作采样不超过该值。它以躯干为参照；机身移动看“机身最大偏移”指标。试管取放还单列取放段的右手误差。

[arms.yaml](../../../config/arms.yaml) 共用手臂和腰部的 PD 与重力补偿参数。手臂利用关节反馈补偿剩余的慢速偏差。`waist` 按偏航、横滚、俯仰配置。实机每次启动 demo 重新读取参数，仿真修改后重启。动作报告包括腰部最大偏离，默认保存到运行端 `logs/evaluation/<时间>_工位动作/`。实机网页结束导航时，手臂报告随本轮 ZIP 自动下载；无线终端启动时随该轮记录取回。网页可从动作卡片点击「查看动作报告」。开发复测启动时指定 `evaluation_dir:=logs/development`。

机身偏移以动作开始位置为起点；与导航同时执行时，也包含正常行走距离。比较静站稳定性时，在原地运行同一动作。

`blend_seconds` 是开始接管上肢的时间，`release_hold_seconds` 是收臂到位后的保持时间，`release_seconds` 是交还时间。默认分别为 1 秒、0.25 秒和 2 秒。

`workstation.py` 定义工位动作的手部目标和顺序。`model.py` 从项目 URDF 计算手臂运动和上肢重力力矩，`motion.py` 生成关节轨迹，`hardware.py` 写 Arm SDK，`runner.py` 运行独立实机测试，`runtime.py` 按需启停进程，`service.py` 管理任务和采样。复杂动作在独立计算进程准备轨迹，期间反馈循环继续更新。[设计原理与选参依据](../../../设计原理.md#工位上肢动作)
