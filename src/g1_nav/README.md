# Python功能模块

本包负责配置和运行编排，由 [scripts/start.sh](../../scripts/start.sh) 和ROS launch调用。日常使用 [统一命令](../../scripts/README.md)，不需要进入模块目录单独运行脚本。

| 目录 / 文件 | 输入 → 主要输出 |
|---|---|
| [configuration/](configuration/README.md) | hardware及模板 → config/generated运行参数 |
| [bringup/](bringup/README.md) | 配置、启动选项 → 实机建图、导航或仿真进程 |
| [robot/](robot/README.md) | 速度、定位和障碍证据 → 受保护速度；只读关节反馈 → JointState |
| [localization/](localization/README.md) | FAST-LIO及关节姿态 → 导航里程计、TF |
| [mapping/](mapping/README.md) | 在线建图、数据库或原始扫描 → 定位与规划地图 |
| [camera/](camera/README.md) | 相机配置、远端图像 → PC2服务和本机转发话题 |
| [stations/](stations/README.md) | 当前位置或地图坐标 → 点位文件、Nav2顺序目标和显示 |
| [evaluation/](evaluation/README.md) | 导航状态、位姿和可用真值 → CSV、HTML报告 |
| [simulation/](simulation/README.md) | 场景、地图和安全速度 → MuJoCo 仿真 |
| [arms/](arms/README.md) | 停稳状态、动作和关节反馈 → 手臂指令与稳定性报告 |
| [web/](web/README.md) | 浏览器地图、点位、参数、导航操作与报告 |
| [tests/](tests/README.md) | 本地数据、模拟对象 → 离线回归结果 |
| [wireless.py](wireless.py) | 两端连接配置 → SSH启动、RViz显示和日志取回 |
| [paths.py](paths.py) | 当前项目路径 → 配置、地图、模板和构建缓存路径 |

在项目根目录通过统一入口启动；开发终端用 `source scripts/env.sh` 加载环境，修改C++依赖后按 [构建文档](../../docs/build.md)重新编译。ROS包名为g1_nav，Python导入统一使用 `g1_nav.*`；资源仍依赖当前仓库，不作为脱离仓库的独立安装包使用。

配置、地图和记录分别写入根目录 `config/`、`maps/`、`logs/`。开发复测使用 `evaluation_dir:=logs/development`。无线入口复用已有导航和速度接口，操作见 [PC2指南](../../docs/G1_PC2用户使用.md)，完整数据流见 [设计原理](../../设计原理.md)。
