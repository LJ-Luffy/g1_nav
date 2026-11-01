# 仿真后端

Gazebo的传感器与ROS适配目前位于上级 [bridge.py](../bridge.py)，世界生成由 [prepare.py](../prepare.py) 完成；外观更新插件位于 [g1_navigation/src/simulation/](../../../g1_navigation/src/simulation/gazebo_visuals.cpp)。本目录保存MuJoCo关节动力学相关实现：

| 文件 | 用途 |
|---|---|
| [locomotion.py](locomotion.py) | 独立依赖环境、策略资源与机器人模型准备 |
| [mujoco_bridge.py](mujoco_bridge.py) | 关节策略、动力学、模拟雷达/IMU、ROS输入输出 |
| [display.py](display.py) | 独立三维观察窗口及状态显示 |
| [graphics.py](graphics.py) | 图形设备和窗口环境选择 |

输入为共用场景、项目生成参数和安全速度；输出为模拟传感器、里程计、真值及显示状态。MuJoCo环境与策略缓存位于 `~/.cache/g1_nav/locomotion/`，本次运行文件位于 `~/.cache/g1_nav/simulation/`。启动必须走[统一仿真入口](../README.md)，保留本机ROS域隔离与资源限制；不直接运行后端脚本，也不连接实机SDK。Ctrl+C结束整套仿真。
