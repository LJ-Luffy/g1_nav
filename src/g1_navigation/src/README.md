# C++实现文件

本目录由launch或Nav2插件加载，输入为点云、地图、TF和导航状态；主要输出如下表。修改后在项目根目录[重新编译g1_navigation](../../../docs/build.md#编译)并重启程序，编译和离线检查记录放logs/development。参数入口与插件清单见[软件包说明](../README.md)。

| 文件 | 职责 |
|---|---|
| [livox_cloud_converter.cpp](livox_cloud_converter.cpp) | 逐点时间与自身过滤、统一去畸变邻域、地面分类及odom中的标障证据 |
| [gicp_localizer.cpp](gicp_localizer.cpp) | GICP定位、初始位姿及质量检查 |
| [localization_registration.hpp](localization_registration.hpp) | 定位配准共用计算 |
| [localization_map.hpp](localization_map.hpp) | 静态地图特征预计算、空间索引与附近子图缓存 |
| [g1_goal_planner.cpp](g1_goal_planner.cpp) | 原生二维搜索包装、矩形路线复核及保持机身朝向的离台路径 |
| [g1_heading_controller.cpp](g1_heading_controller.cpp) | 原生控制器衔接、受约束停靠处的提前转向、当前步态的刹停衔接及可站位姿的末段修正 |
| [g1_motion_critic.cpp](g1_motion_critic.cpp) | MPPI行走偏好、批准输出反馈及跨周期指令变化评分 |
| [g1_precision_goal_checker.cpp](g1_precision_goal_checker.cpp) / [precision_control.hpp](precision_control.hpp) | 到达误差、停稳确认、刹停扫掠及巡航评分共用计算 |
| [g1_navigation_bt.cpp](g1_navigation_bt.cpp) | 目标有效性、等待与脱困调度 |
| [g1_escape_behavior.cpp](g1_escape_behavior.cpp) | Nav2行为服务器中的固定odom出口短移脱困执行 |
| [navigation_recovery_geometry.hpp](navigation_recovery_geometry.hpp) | 轮廓碰撞、连通性、路线及恢复几何 |
| [escape_attempts.hpp](escape_attempts.hpp) | 脱困终止性失败记录、临时失败冷却、成功方向复用和动作UUID编码 |
| [g1_obstacle_layer.cpp](g1_obstacle_layer.cpp) | ConfirmedObstacleLayer：同高度射线清障、近远分区的有时限动态记忆 |
| [station_tool.cpp](station_tool.cpp) | RViz Mark Station交互 |

这些组件共享的速度出口和恢复关系见[设计原理](../../../设计原理.md)，不要另起并行速度发送进程。

`/livox/obstacle_marking_points` 使用 `odom` 和原参考时间，供最终速度保护直接接收；代价图的 `/livox/obstacle_points` 保持帧末雷达坐标，并携带每束射线在odom中的实际起点。两者复用同一次运动轨迹，不重复去畸变。
