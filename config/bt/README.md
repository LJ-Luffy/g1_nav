# Nav2行为树

本目录定义收到目标后的任务调度，由生成的nav2.yaml引用。输入为Nav2目标、地图和保护状态，输出为路径跟踪或脱困Action及恢复状态，不另起速度发送链。

| 文件 | 使用任务 |
|---|---|
| [navigate.xml](navigate.xml) | 单目标NavigateToPose |
| [navigate_through_poses.xml](navigate_through_poses.xml) | 多点NavigateThroughPoses |

用户通过 [统一导航命令](../../README.md#4-实机导航)自动加载；开发修改后重启导航。XML与G1NavigationSupervisor、G1CanEscape、G1Escape等 [C++插件](../../src/g1_navigation/src/README.md)需配套，参数生成见 [generate_config.py](../../src/g1_nav/configuration/generate_config.py)。

流程包括目标检查、周期规划/跟踪、数据异常等待、堵路等待和持续停滞后的受保护短移。新规划成功替换路径，失败时检查现有路线后决定是否继续。新目标尚无路线时，短移前需先从候选出口试算到目标的路线。停住、等待和脱困都不表示到达。

日常可在hardware设置blocked_wait_timeout（0持续等待）和enable_backtrack_recovery。状态由 `/g1_navigation/recovery_status` 和 `/g1_navigation/escape_status` 提供，显示见 [RViz说明](../rviz/README.md)。完整调度、预算、准入与终止条件集中在 [设计原理](../../设计原理.md#5-停车等待与脱困)，固定odom出口等Action约定也以该文档为准。
