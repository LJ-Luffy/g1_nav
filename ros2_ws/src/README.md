# ROS源码目录

| 目录 | 内容 | 来源 |
|---|---|---|
| [livox_ros_driver2/](livox_ros_driver2/README.md) | MID360S点云与IMU驱动 | Livox Git子模块 |
| [FAST_LIO_ROS2/](FAST_LIO_ROS2/README.md) | 雷达/IMU融合里程计 | FAST-LIO Git子模块 |
| [g1_navigation/](g1_navigation/README.md) | 点云处理、GICP、Nav2扩展与RViz标点工具 | 本项目 |
| [g1_description/](g1_description/README.md) | G1 URDF及连杆网格 | 宇树官方模型 |

Nav2与RTAB-Map从系统ROS软件包安装，不在这里维护源码。上游子模块保留自己的README和许可；缺失时在项目根目录执行 `git submodule update --init --recursive`。

编译见[工作空间说明](../README.md)，部署和操作见[项目README](../../README.md)，各模块的连接与参数依据见[设计原理](../../设计原理.md)。
