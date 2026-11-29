# 点云、定位与Nav2扩展包

保存本项目C++节点、Nav2插件、RViz标点工具及几何回归测试。输入为雷达、TF、地图和Nav2目标，输出定位、障碍证据、路径、控制指令及状态；最终速度准入位于 [Python实机接口](../g1_nav/robot/README.md)。

| 实现 | 职责 |
|---|---|
| livox_cloud_converter | 点云转换、逐点自身过滤和运动补偿、近场回波确认、地面及标障/清障观测 |
| gicp_localizer | 三维地图匹配、质量检查和map→odom定位 |
| G1RoutePlanner | 包装Smac 2D/NavFn，矩形路线复核及绕路搜索 |
| G1HeadingController | 衔接MPPI/RPP，受约束站位对齐、末段修正及刹停衔接 |
| G1MotionCritic | MPPI行走偏好及跨周期指令变化软评分 |
| G1PrecisionGoalChecker | 位置、朝向和连续停稳确认 |
| g1_navigation_bt / G1Escape | 目标、数据检查、等待及受保护的多方向短移脱困 |
| ConfirmedObstacleLayer | 标记、实测射线清除和有时限动态障碍记忆 |
| Mark Station | RViz独立标定工具，保存位置和朝向，不提交导航目标 |

## 编译与使用

在**运行导航的电脑、项目根目录**完成依赖及首次完整编译后，修改本包可增量编译：

```bash
bash scripts/start.sh build --packages-select g1_navigation
bash scripts/start.sh test
```

两条命令都不驱动机器人，结果在logs/development。重启建图或导航才能加载新节点和插件，完整构建见 [build.md](../../docs/build.md)，日常参数见 [config](../../config/README.md)。

## 目录与注册文件

- [src/](src/README.md)：节点、插件和共用头文件；[test/](test/)：离线几何与控制回归。
- [CMakeLists.txt](CMakeLists.txt)、[package.xml](package.xml)：构建与依赖。
- planners.xml、controllers.xml、critics.xml、behaviors.xml、costmap_layers.xml、rviz_tools.xml：插件注册，与对应实现配套维护。

全局、局部地图默认均使用ConfirmedObstacleLayer；ReliableSimulationObstacleLayer仅为兼容保留。活动参数以生成的nav2.yaml为准，模块关系、算法和保护门槛见 [设计原理](../../设计原理.md)。

近场回波检查覆盖弱信号和中等置信点；用真实连续观测确认新障碍，借用历史的边缘点保留原参考位置。规则与研究依据见 [回波置信度与近场支持](../../设计原理.md#回波置信度与近场支持)，对应回归在 [test_cloud_self_filter.cpp](test/test_cloud_self_filter.cpp)，由上面的 `test` 命令运行。
