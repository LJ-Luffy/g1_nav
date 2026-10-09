# C++ 源码

| 文件 | 输入与输出 |
|---|---|
| [livox_cloud_converter.cpp](livox_cloud_converter.cpp) | `/livox/lidar` → 原始 `/livox/points`；导航时按当前地面生成障碍标记点 `/livox/obstacle_marking_points` 和扫空点 `/livox/obstacle_points` |
| [gicp_localizer.cpp](gicp_localizer.cpp) | `/cloud_registered_body`、`map.pcd` 与初始位姿 → `/localization_pose` 和 `map → odom` TF |
| [g1_motion_critic.cpp](g1_motion_critic.cpp) | MPPI 候选轨迹 → 无效低速和横移评分；允许必要转身，由上级 `critics.xml` 注册 |
| [g1_heading_controller.cpp](g1_heading_controller.cpp) | 全局路径、位姿、代价地图 → 安全转身或 MPPI 速度；由上级 `controllers.xml` 注册 |

GICP 通过 RViz 的 **2D Pose Estimate** 接收 `/initialpose`，用于重启或移动机器人后的初始定位。

修改 C++ 后需要重新编译，步骤见 [工作空间说明](../../../README.md)。包用途和运行入口见 [上级目录](../README.md)。
