# 里程计与雷达坐标适配

将FAST-LIO的传感器里程计转换为机器人导航里程计，保留完整机身姿态并提供脚下水平参考；本模块不发送运动指令。

| 文件 | 输入 → 输出 |
|---|---|
| [odom_adapter.py](odom_adapter.py) | `/Odometry`、安装标定及测量时刻关节TF → `/odom`、`odom→base_footprint→base_link` |
| [mount_geometry.py](mount_geometry.py) | 官方中立模型、用户标定和当前关节变换 → 测量时刻雷达外参 |

由实机与仿真launch调用，不单独维护一套用户参数。在项目根目录使用 [建图或导航入口](../../../README.md)，修改C++定位实现后在运行机器上重新 [编译](../../../docs/build.md#编译)并重启。

建图模式允许有效历史位姿按原测量时间发布，导航模式继续执行实时新鲜度检查。关节反馈或所需TF缺失时暂停补偿，不用中立姿态冒充当前测量。坐标变换、滤波和时间戳规则见 [定位与坐标系](../../../设计原理.md#2-定位与坐标系)。

地图匹配由 [C++ GICP](../../g1_navigation/src/gicp_localizer.cpp)完成，输出map→odom和localization_pose；质量与耗时在 `/localization_status`。实机成功匹配后，地图目录保存一份 `.localization_pose.json` 供同位置重启验证，搬动较远仍需提供初始位置。

RViz二维图位于固定高度平面，模型来自完整三维坐标链。模型看似悬在二维图上时，按设计文档对照三维地面、外参和关节姿态检查。修改导航参考链后需复核实际标定站位，不自动覆盖地图或点位。
