# MuJoCo关节步态后端

运行G1关节动力学、行走策略和模拟传感器。ROS 传感器及速度适配见 [bridge.py](../bridge.py)。

| 文件 | 输入 → 输出 |
|---|---|
| [locomotion.py](locomotion.py) | 固定资源清单、共用场景和G1模型 → 环境、策略及MuJoCo模型 |
| [decoupled.py](decoupled.py) | 实测 29 关节状态与底盘速度 → GR00T 腿腰动作。工位测试介入腰部保持和双臂轨迹 |
| [mujoco_bridge.py](mujoco_bridge.py) | 模型、策略和安全速度 → 关节运动、雷达/IMU、ROS状态与真值 |

在项目根目录按 [仿真入口](../README.md) 启动。首次执行 `simulation setup`。环境和策略在 `~/.cache/g1_nav/locomotion/`，单轮模型与状态在 `~/.cache/g1_nav/simulation/`。在启动终端按 Ctrl+C 结束。

雷达与内部IMU随躯干及腰部关节运动，模拟传感器、物理时间、策略频率和实时倍率的定义见 [设计原理](../../../../设计原理.md#仿真模型与资源约束)。公开策略不能复现实机闭源运控的全部响应。

接触外部障碍时评价保留碰撞失败记录，物理和导航继续运行供观察退出；后来到达不改记成功。跌倒或物理状态异常会结束仿真。显示辅助在 [rendering/](../rendering/README.md)，场景搭建在 [scenes/](../scenes/README.md)。
