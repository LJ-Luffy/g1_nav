# 实机接口与运动保护

本目录负责最终速度准入、宇树高层接口和关节反馈。实机与仿真复用同一运动保护；仿真输出到仿真执行器。实机行走启动后，可并行启动独立的[工位动作](../arms/README.md#实机)。

| 文件 | 输入 → 输出 |
|---|---|
| [g1_cmd_bridge.py](g1_cmd_bridge.py) | 平滑速度、里程计、定位和障碍证据 → SDK速度或拟输出速度，以及保护状态 |
| [motion_safety.py](motion_safety.py) | 原测量点、实测运动、轮廓和候选速度 → 刹停与退出几何的准入结果 |
| [unitree_joint_state_bridge.py](unitree_joint_state_bridge.py) | 宇树LowState → JointState及真实/静态来源状态 |

由 [launch](../bringup/README.md)启动，常用入口在**运行导航的电脑、项目根目录**执行：

```bash
bash scripts/start.sh navigation                       # 默认只检查，不发实机速度
bash scripts/start.sh navigation enable_motion:=true   # 允许实机行走，二选一运行
```

实机运动需网络、定位、模型、关节反馈及当前运控状态就绪。启动终端Ctrl+C结束并等待报告；模式检查不自动切换宇树运控。SDK来源见 [third_party](../../../third_party/README.md)。

最终保护接收 `odom` 坐标、原测量时间的 `/livox/obstacle_marking_points`，输出 `/cmd_vel_safe` 和 `/g1_cmd_status`。普通速度经同一平滑和刹停检查，数据异常或保护触发时停车。脱困、数据时效、SDK看门狗、低速退出和诊断字段统一见 [停车、等待与脱困](../../../设计原理.md#5-停车等待与脱困)。

日常记录由独立评价模块保存；开发复测追加 `evaluation_dir:=logs/development`。不要另启并行速度发送进程。
