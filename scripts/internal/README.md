# 内部实现

这些文件由统一脚本入口或 launch 文件调用。日常操作见 [scripts/README.md](../README.md)。

| 文件 | 作用 |
|---|---|
| [generate_config.py](generate_config.py) | 将硬件和模型配置转换为各节点运行参数 |
| [export_map.py](export_map.py) | 合并三维点云、二维地图和离线导出流程 |
| [odom_adapter.py](odom_adapter.py) | FAST-LIO 里程计转换和机器人 TF |
| [g1_cmd_bridge.py](g1_cmd_bridge.py) | 速度限幅、数据有效性检查和 G1 速度接口 |
| [unitree_joint_state_bridge.py](unitree_joint_state_bridge.py) | 读取机器人关节反馈，显示模型姿态 |
| [launch_common.py](launch_common.py) | 建图、导航共用的节点启动组合 |
| [common.py](common.py) | 配置校验、统一 DDS 选择与环境、坐标变换辅助函数 |
| [camera_control.py](camera_control.py) | 配置及远程启停 PC2 相机服务，检查实际图像是否到达 |
| [camera_relay.py](camera_relay.py) | 独立接收相机，通过有界共享内存向本机 RViz 转发最新原始帧 |
| [motion_safety.py](motion_safety.py) | 障碍点云的运动补偿、轮廓刹停检查和近障降速；供速度桥调用 |
| [navigation_metrics.py](navigation_metrics.py) | 只读记录导航结果与过程，异步保存 CSV，结束后生成离线图表报告 |

## 相机服务文件

`camera setup` 配置以下文件，保持开机自启关闭；重复执行会更新本项目管理的服务文件。

| 位置 | 用途 |
|---|---|
| PC2：`~/realsense_ws/g1_camera_service.sh` | 加载 Foxy 和相机工作空间，启动 RealSense 驱动 |
| PC2：`~/realsense_ws/g1_camera_params.yaml` | 彩色图像分辨率、帧率、QoS 和深度流开关；由电脑配置同步生成 |
| PC2：`/etc/systemd/system/g1-camera.service` | 管理相机进程 |
| PC2：`/etc/sudoers.d/g1-camera` | 仅授予该服务启停及日志查看权限 |
| 电脑：`~/.ssh/g1_camera_ed25519` | 专用 SSH 登录密钥 |

PC2 沿用现有的 `ros2 launch realsense2_camera rs_launch.py`，RealSense SDK 库从 `/opt/ros/noetic/lib/aarch64-linux-gnu` 加载。DDS 类型读取 `hardware.yaml` 的 `dds.camera`；`camera start/restart` 先检查 PC2 的所选 DDS 组件，再同步本项目管理的启动与参数文件；已在采集时，`start` 保持当前流，`restart` 应用新参数。配置服务不会重新编译驱动，也不会结束其他相机进程。

建图、定位、规划和控制之间的关系见 [设计原理](../../设计原理.md)。
