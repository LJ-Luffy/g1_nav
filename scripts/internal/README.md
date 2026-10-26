# 内部实现

统一入口和launch文件调用这些模块，日常命令见 [操作说明](../README.md)。

| 文件 | 职责 |
|---|---|
| [generate_config.py](generate_config.py) | 从硬件参数和上游模板生成运行配置 |
| [common.py](common.py) | 默认值、外参、配置校验、DDS环境 |
| [launch_common.py](launch_common.py) | 硬件检查、共用节点、模型和自身过滤几何 |
| [export_map.py](export_map.py) | 在线三维与二维导出、离线二维重建、备用PCD投影 |
| [odom_adapter.py](odom_adapter.py) | 传感器里程计转换与导航坐标系 |
| [unitree_joint_state_bridge.py](unitree_joint_state_bridge.py) | 只读关节反馈，供显示和自身回波过滤 |
| [g1_cmd_bridge.py](g1_cmd_bridge.py) | 数据时效、速度平滑衔接、最终保护及G1高层接口 |
| [motion_safety.py](motion_safety.py) | 点云运动补偿、轮廓与完整刹停扫掠检查 |
| [camera_control.py](camera_control.py) | PC2服务配置、远程启停、实际图像检查 |
| [camera_relay.py](camera_relay.py) | 分进程接收及有界共享内存转发最新帧 |
| [navigation_metrics.py](navigation_metrics.py) | 只读评价、CSV写入、用户报告与配置快照 |
| [stations.py](stations.py) | 地图绑定点位存储、Nav2顺序任务、RViz标记与近期轨迹 |

速度链为 `/cmd_vel_nav → velocity_smoother → /cmd_vel → g1_cmd_bridge → SDK`。批准结果同时发布到 `/cmd_vel_safe`，供仿真使用。正常跟踪和后退恢复共用这条出口，停车保护解除后从最后批准的速度重新加速。

## 相机服务文件

`camera setup` 按 [camera.yaml](../../config/camera.yaml) 配置以下文件，保持开机自启关闭：

| 位置 | 职责 |
|---|---|
| PC2：`~/realsense_ws/g1_camera_service.sh` | 加载Foxy和相机工作空间，启动驱动 |
| PC2：`~/realsense_ws/g1_camera_params.yaml` | 采集尺寸、帧率、QoS及深度开关 |
| PC2：`/etc/systemd/system/g1-camera.service` | 采集进程管理 |
| PC2：`/etc/sudoers.d/g1-camera` | 本项目服务控制所需权限 |
| 电脑：`~/.ssh/g1_camera_ed25519` | 专用SSH密钥 |

工作空间和密钥路径可由配置改变。服务依赖PC2已有SDK与驱动，启动模板加入 `/opt/ros/noetic/lib/aarch64-linux-gnu` 库路径。`start` 复用已运行的服务，`restart` 同步参数并重启；两者检查实际图像是否到达。

SSH只用于服务管理，图像使用ROS 2。数据流见 [设计原理](../../设计原理.md)，首次条件见 [相机配置](../../config/README.md#相机配置)。
