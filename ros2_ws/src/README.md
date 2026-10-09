# ROS 软件包

| 目录 | 用途 | 来源 |
|---|---|---|
| [livox_ros_driver2/](livox_ros_driver2/README.md) | 接收 MID360S 点云和 IMU | Livox 子模块 |
| [FAST_LIO_ROS2/](FAST_LIO_ROS2/README.md) | 雷达与 IMU 融合里程计 | FAST-LIO 子模块 |
| [g1_navigation/](g1_navigation/README.md) | 点云转换、GICP 定位和导航控制插件 | 本项目 |
| [g1_description/](g1_description/README.md) | G1 机器人模型 | 宇树官方模型 |

Nav2 和 RTAB-Map 通过系统 ROS 软件包安装，源码不放在这里。编译步骤见 [工作空间说明](../README.md)，完整部署见 [项目 README](../../README.md)。
