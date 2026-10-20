# 点云、定位与导航插件

| 实现 | 职责 |
|---|---|
| `livox_cloud_converter` | 点云转换、地面分类、自身回波过滤、障碍标记与扫空射线 |
| `gicp_localizer` | 三维地图匹配、定位质量检查及 `map → odom` |
| `G1RoutePlanner` | 包装原生Smac 2D/NavFn，复核行进路段矩形扫掠并搜索绕路 |
| `G1HeadingController` | 原生MPPI/RPP的路线朝向辅助与安全转身检查 |
| `G1MotionCritic` | MPPI的前进偏好、低速响应及近目标接近评分 |
| `g1_navigation_bt` | 静态目标检查、保留目标等待及受保护的原生BackUp |
| `ReliableSimulationObstacleLayer` | 仿真使用的标准障碍层，仅调整点云订阅QoS |

实机默认使用原生ObstacleLayer。文件中的 `ConfirmedObstacleLayer` 是可选实现，当前生成配置不加载它。活动配置以 `config/generated/nav2.yaml` 为准。

源码职责见 [src/README.md](src/README.md)，参数与组合见 [配置说明](../../../config/README.md)，编译见 [工作空间](../../README.md)。

检测到Gazebo开发库时，随包编译 [gazebo_visuals.cpp](../../../simulation/gazebo_visuals.cpp)；该插件只用于仿真外观，不接管实机步态。
