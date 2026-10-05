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
| [common.py](common.py) | 配置校验、路径和坐标变换辅助函数 |

建图、定位、规划和控制之间的关系见 [设计原理](../../设计原理.md)。
