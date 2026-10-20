# C++源码

| 文件 | 职责 |
|---|---|
| [livox_cloud_converter.cpp](livox_cloud_converter.cpp) | 地面、自身及障碍过滤，分别发布标记点和扫空点 |
| [gicp_localizer.cpp](gicp_localizer.cpp) | 当前扫描与三维地图匹配，处理初始位姿和质量检查 |
| [g1_goal_planner.cpp](g1_goal_planner.cpp) | `G1RoutePlanner`：原生二维搜索、矩形行进复核及有界绕路搜索 |
| [g1_heading_controller.cpp](g1_heading_controller.cpp) | 单个原生控制器的路线朝向辅助与安全转身 |
| [g1_motion_critic.cpp](g1_motion_critic.cpp) | MPPI中的自然行走软评分 |
| [g1_navigation_bt.cpp](g1_navigation_bt.cpp) | 目标有效性、数据等待、堵路等待、近期退路与原生后退恢复 |
| [navigation_recovery_geometry.hpp](navigation_recovery_geometry.hpp) | 完整轮廓碰撞、静态连通性及路线复核几何 |
| [g1_obstacle_layer.cpp](g1_obstacle_layer.cpp) | 仿真可靠订阅的标准障碍层，以及默认不加载的可选高度记忆层 |

运行配置见 [上级说明](../README.md)。修改源码后需重新编译；操作步骤见 [项目README](../../../../README.md)。
