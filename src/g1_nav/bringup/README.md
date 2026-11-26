# 启动编排

本目录把驱动、定位、Nav2、显示和记录器组织成完整进程组。用户配置来自根目录config，地图与结果写入maps、logs，节点关系见 [设计原理](../../../设计原理.md#项目结构与模块边界)。

| 文件 | 启动内容 |
|---|---|
| [mapping.launch.py](mapping.launch.py) | 雷达、FAST-LIO、里程计转换、RTAB-Map、模型及可选RViz |
| [navigation.launch.py](navigation.launch.py) | 雷达、FAST-LIO、GICP、Nav2、速度接口、模型、相机及评价 |
| [simulation.launch.py](simulation.launch.py) | MuJoCo、定位、Nav2及评价 |
| [session.py](session.py) | 导航会话身份、网页结束请求和本轮报告状态 |
| [launch_common.py](launch_common.py) | 配置检查、共用节点、模型、自身过滤几何和DDS环境 |

在**运行导航的电脑、项目根目录**使用统一入口：

```bash
bash scripts/start.sh mapping sigterm_timeout:=60
# 与建图分开运行；默认不发送实机速度
bash scripts/start.sh navigation
# 需要实机行走时，退出前一程序再运行
bash scripts/start.sh navigation enable_motion:=true
```

建图由遥控器带动，在线save成功后再Ctrl+C；导航在启动终端Ctrl+C并等待报告。前置连接与保存步骤见 [主README](../../../README.md)，PC2使用 [容器指南](../../../docs/G1_PC2用户使用.md)。

## 常用参数

| 参数 | 默认值 / 适用入口 |
|---|---|
| `rviz:=false` | 建图/导航默认true；false不打开显示 |
| `enable_motion:=true` | 导航默认false；true允许输出实机速度 |
| `camera:=false` | 导航默认true；仅camera和rviz同时开启时请求启动PC2相机服务 |
| `evaluation:=false` | 实机默认auto跟随hardware；仿真默认true |
| `evaluation_dir:=logs/development` | 导航/仿真默认logs/evaluation；开发复测必须指定开发目录 |
| `robot_profile:=g1_29dof_rev_1_0` | 建图/实机导航的默认型号，配置见robot_models.yaml |
| `enable_robot_model:=false` / `enable_joint_feedback:=false` | 建图/实机导航默认均true；关闭仅用于诊断，实机运动要求均开启 |
| `sigterm_timeout:=60` | 给进程退出收尾留出60秒，不是运行60秒后自动停止 |

参数以 `名称:=值` 追加到统一命令末尾。相机启动失败不终止导航，导航退出不停止已有采集；需单独camera stop。启动会检查硬件、网卡和 [生成配置](../../../config/generated/README.md)是否就绪，不修改系统网络。仿真任务和后端参数见 [仿真README](../simulation/README.md#启动选项)。
