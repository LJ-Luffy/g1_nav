# MuJoCo步态后端

本目录保存G1关节动力学与行走策略的运行代码：

| 文件 | 用途 |
|---|---|
| [locomotion.py](locomotion.py) | 依赖环境、策略资源、机器人模型和场景转换 |
| [mujoco_bridge.py](mujoco_bridge.py) | 策略推理、动力学、模拟雷达/IMU和ROS输入输出 |

输入为公共场景、机器人模型、策略与安全速度，输出为模拟传感器、关节状态和真值。环境缓存位于~/.cache/g1_nav/locomotion/，单轮运行位于~/.cache/g1_nav/simulation/。Gazebo适配位于上级[bridge.py](../bridge.py)，两个后端的显示辅助统一在[rendering](../rendering/README.md)。

从[统一仿真入口](../README.md)选择backend:=mujoco启动，Ctrl+C结束。
