# 实机接口与运动保护

| 文件 | 输入与输出 |
|---|---|
| [g1_cmd_bridge.py](g1_cmd_bridge.py) | 接收ROS速度、定位与保护状态，检查当前FSM后通过宇树SDK输出速度 |
| [motion_safety.py](motion_safety.py) | 处理点云补偿、机器人轮廓及刹停扫掠检查，供实机和仿真共用 |
| [unitree_joint_state_bridge.py](unitree_joint_state_bridge.py) | 只读关节反馈并发布JointState，供显示及自身回波过滤使用 |

由[启动编排](../bringup/README.md)调用。项目不主动切换宇树运控模式；`navigation` 默认不发送实机运动速度，明确使用 `enable_motion:=true` 才开启速度输出。操作命令见[实机导航](../../../README.md#4-实机导航)，SDK位于 [third_party/](../../../third_party/README.md)。保护、等待与脱困关系见[设计原理](../../../设计原理.md#5-停车等待与脱困)。
