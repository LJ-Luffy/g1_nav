# 项目源码

本目录保存本项目维护的三个ROS包。上游驱动和SDK位于 [third_party/](../third_party/README.md)，Nav2与RTAB-Map由系统ROS软件包提供。

| 目录 / ROS包 | 职责 | 主要入口 |
|---|---|---|
| [g1_nav/](g1_nav/README.md) | Python配置、启动、实机接口、地图、相机、标定点、评价和仿真 | scripts/start.sh及launch |
| [g1_navigation/](g1_navigation/README.md) | C++点云、GICP、Nav2插件与RViz标点工具 | launch和插件注册文件 |
| [g1_description/](g1_description/README.md) | 官方G1 URDF及连杆网格 | 模型显示、自身回波过滤 |

在**导航电脑、项目根目录**执行 `bash scripts/start.sh build` 编译，`bash scripts/start.sh test` 运行离线检查；两者均不驱动机器人，结果保存到 `logs/development/`。依赖和构建缓存见 [构建说明](../docs/build.md)。修改C++或模型后需重新编译、重启相关程序；Python入口优先加载当前检出的源码。

用户配置在 `config/`，地图在 `maps/`，运行记录在 `logs/`，构建产物在仓库外。源码目录不保存运行数据。日常操作见 [主README](../README.md)，模块边界、数据流和算法约束见 [设计原理](../设计原理.md#项目结构与模块边界)。功能变化需同步相关README、设计说明及报告模板。
