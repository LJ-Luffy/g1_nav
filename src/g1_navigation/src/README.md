# C++实现文件

修改这里后需[重新编译g1_navigation](../../../docs/build.md#编译)并重启程序。参数入口与插件清单见[软件包说明](../README.md)。

| 文件 | 职责 |
|---|---|
| [livox_cloud_converter.cpp](livox_cloud_converter.cpp) | 点云逐点时间处理、地面/自身过滤和障碍证据 |
| [gicp_localizer.cpp](gicp_localizer.cpp) | GICP定位、初始位姿及质量检查 |
| [localization_registration.hpp](localization_registration.hpp) | 定位配准共用计算 |
| [g1_goal_planner.cpp](g1_goal_planner.cpp) | 原生二维搜索包装、矩形路线复核及保持机身朝向的离台路径 |
| [g1_heading_controller.cpp](g1_heading_controller.cpp) | 原生控制器衔接、靠墙目标对齐及原始容差内可站位置的末段修正 |
| [g1_motion_critic.cpp](g1_motion_critic.cpp) | MPPI行走偏好与指令变化评分 |
| [g1_precision_goal_checker.cpp](g1_precision_goal_checker.cpp) / [precision_control.hpp](precision_control.hpp) | 到达误差、停稳确认、刹停扫掠及巡航评分共用计算 |
| [g1_navigation_bt.cpp](g1_navigation_bt.cpp) | 目标有效性、等待与脱困调度 |
| [g1_escape_behavior.cpp](g1_escape_behavior.cpp) | Nav2行为服务器中的短移脱困执行 |
| [navigation_recovery_geometry.hpp](navigation_recovery_geometry.hpp) | 轮廓碰撞、连通性、路线及恢复几何 |
| [g1_obstacle_layer.cpp](g1_obstacle_layer.cpp) | 当前共用的ConfirmedObstacleLayer及兼容层 |
| [station_tool.cpp](station_tool.cpp) | RViz Mark Station交互 |

这些组件共享的速度出口和恢复关系见[设计原理](../../../设计原理.md)，不要另起并行速度发送进程。
