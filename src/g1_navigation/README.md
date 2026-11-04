# 点云、定位与Nav2扩展包

本项目的C++节点、Nav2插件、RViz标点工具及回归测试在此。用户参数入口在 [config/](../../config/README.md)，编译步骤见[工作空间说明](../../docs/build.md#编译)。

| 实现 | 职责 |
|---|---|
| `livox_cloud_converter` | 点云转换、自身回波过滤、地面与障碍/清障观测 |
| `gicp_localizer` | 三维地图匹配、质量检查及map→odom定位 |
| `G1RoutePlanner` | 包装Smac 2D/NavFn，复核矩形路线并搜索绕路 |
| `G1HeadingController` | 衔接MPPI/RPP、靠墙目标对齐、小范围位置修正与停稳确认 |
| `G1MotionCritic` | MPPI自然行走与指令变化软评分；目标位姿使用原生评分 |
| `G1PrecisionGoalChecker` | 位置、朝向与连续停稳确认 |
| `g1_navigation_bt` / `G1Escape` | 目标与数据检查、等待，以及多方向短移脱困 |
| `ConfirmedObstacleLayer` | 实机和仿真共用的障碍标记、清除与动态记忆层 |
| `Mark Station` | RViz标定位置和朝向，不发送导航目标 |

当前全局和局部地图均加载ConfirmedObstacleLayer。`ReliableSimulationObstacleLayer` 仍在插件清单中供兼容使用，不是当前默认层；活动参数以生成的nav2.yaml为准。

## 目录与注册文件

- [src/](src/README.md)：节点、插件源码及共用头文件。
- `test/`：点云、自身过滤、定位、精调和恢复几何测试。
- `planners.xml`、`controllers.xml`、`critics.xml`、`behaviors.xml`、`costmap_layers.xml`、`rviz_tools.xml`：插件注册。
- [CMakeLists.txt](CMakeLists.txt) / [package.xml](package.xml)：构建与依赖。

检测到Gazebo开发库时，也编译 [gazebo_visuals.cpp](src/simulation/gazebo_visuals.cpp) 外观插件。模块关系、门槛与依据见[设计原理](../../设计原理.md)，本README只说明包的组成。
