# 脚本内部实现

这里的Python模块由 [start.sh](../start.sh) 和launch调用；常用操作使用[上级命令说明](../README.md)，无需逐个运行内部文件。数据流、保护及恢复逻辑集中在[设计原理](../../设计原理.md)。

| 文件 | 职责 |
|---|---|
| [common.py](common.py) | 固定默认值、外参、配置校验与DDS环境 |
| [generate_config.py](generate_config.py) | 生成各节点参数及过期检查摘要 |
| [launch_common.py](launch_common.py) | 共用节点、硬件检查与机器人模型参数 |
| [export_map.py](export_map.py) | 三维/二维地图导出、离线重导与备用PCD投影 |
| [odom_adapter.py](odom_adapter.py) | 里程计与导航坐标适配 |
| [unitree_joint_state_bridge.py](unitree_joint_state_bridge.py) | 只读关节反馈，供模型和自身回波过滤 |
| [g1_cmd_bridge.py](g1_cmd_bridge.py) | 运动输入检查、最终速度出口与宇树SDK接口 |
| [motion_safety.py](motion_safety.py) | 点云补偿、轮廓和刹停扫掠检查 |
| [camera_control.py](camera_control.py) | PC2服务安装、启停和图像检查 |
| [camera_relay.py](camera_relay.py) | 独立接收并转发最新相机帧 |
| [navigation_metrics.py](navigation_metrics.py) | 只读记录、CSV与用户报告 |
| [stations.py](stations.py) | 地图绑定点位、顺序导航、标定点和当前任务显示 |

内部参数不应都暴露给用户；常用可调项放在hardware，含义见[配置目录](../../config/README.md)。

## 相机服务文件

`camera setup` 根据 [camera.yaml](../../config/camera.yaml) 创建下列文件，不开启开机自启：

| 位置 | 内容 |
|---|---|
| PC2：`~/realsense_ws/g1_camera_service.sh` | 加载Foxy与相机工作空间，启动驱动 |
| PC2：`~/realsense_ws/g1_camera_params.yaml` | 相机采集参数 |
| PC2：`/etc/systemd/system/g1-camera.service` | systemd采集服务 |
| PC2：`/etc/sudoers.d/g1-camera` | 仅用于本项目服务管理的权限 |
| 导航电脑：`~/.ssh/g1_camera_ed25519` | 专用SSH密钥 |

工作空间和密钥路径可配置。服务依赖PC2已有SDK和驱动；首次条件见[PC2前置条件](../../config/README.md#pc2前置条件)，启停命令见[相机使用](../README.md#相机)。
