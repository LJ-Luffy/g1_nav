# 项目源码

本目录只保存本项目维护的代码。部署与日常操作见[主README](../README.md)，在导航电脑的项目根目录执行 `bash scripts/start.sh build` 编译、`bash scripts/start.sh test` 离线检查；两者均不驱动机器人。

| 目录 / ROS包 | 用途 |
|---|---|
| [g1_nav/](g1_nav/README.md) | Python功能模块：配置、启动、实机接口、地图、相机、标定点、评价及仿真 |
| [g1_navigation/](g1_navigation/README.md) | C++点云处理、GICP、Nav2扩展与RViz标点工具 |
| [g1_description/](g1_description/README.md) | G1 URDF及连杆网格 |

上游驱动和SDK位于 [third_party/](../third_party/README.md)，Nav2与RTAB-Map由系统ROS软件包提供。用户配置留在 `config/`，地图留在 `maps/`，构建产物在仓库外，详见[编译说明](../docs/build.md)。模块间的数据流与实现约束见[设计原理](../设计原理.md#项目结构与模块边界)。
