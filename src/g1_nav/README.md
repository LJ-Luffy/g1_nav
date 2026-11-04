# Python功能模块

由 [scripts/start.sh](../../scripts/start.sh) 与ROS launch调用。常用操作使用[统一命令](../../scripts/README.md)，不需要进入各模块目录运行脚本。

| 目录 / 文件 | 职责 |
|---|---|
| [configuration/](configuration/README.md) | 读取hardware、校验配置、生成节点参数 |
| [bringup/](bringup/README.md) | 实机建图、实机导航和仿真启动编排 |
| [robot/](robot/README.md) | 宇树速度出口、运动保护与只读关节反馈 |
| [localization/](localization/README.md) | 里程计与导航坐标适配 |
| [mapping/](mapping/README.md) | 保存与重导三维、二维地图 |
| [camera/](camera/README.md) | PC2相机服务管理及本机图像转发 |
| [stations/](stations/README.md) | 地图绑定点位、顺序导航和任务显示 |
| [evaluation/](evaluation/README.md) | 只读记录、统计计算与报告生成 |
| [simulation/](simulation/README.md) | 共用场景及Gazebo/MuJoCo后端 |
| [tests/](tests/README.md) | Python离线回归检查 |
| [paths.py](paths.py) | 项目资源与构建缓存路径的统一入口 |

节点读取的配置由根目录 `config/hardware.yaml` 生成，地图与结果写入根目录 `maps/`、`logs/`。不在源码目录保存运行数据。构建会安装名为 `g1_nav` 的ROS包；启动入口优先使用当前检出的源码。开发时通过 `source scripts/env.sh` 加载依赖与模块路径，完整说明见[构建文档](../../docs/build.md)。

修改模块时保持公开命令及ROS接口兼容；算法、安全、恢复和评价口径见[设计原理](../../设计原理.md)。

[wireless.py](wireless.py)复用现有导航入口，通过SSH启动PC2、打开本机RViz并保存/取回会话记录；不实现新的速度控制。配置、启动和停止见[无线用户指南](../../docs/G1_PC2用户使用.md)。
