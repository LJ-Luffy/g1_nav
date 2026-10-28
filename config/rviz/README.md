# RViz显示配置

| 文件 | 用途 |
|---|---|
| [mapping.rviz](mapping.rviz) | 建图点云、地图、机器人模型和TF |
| [navigation.rviz](navigation.rviz) | 相机、地图、定位、路径和代价图 |

建图与导航入口自动加载对应配置，固定坐标系均为 `map`。导航布局为左侧相机、右侧地图；拖动分隔线可调整，按 **Ctrl+S** 保存。关闭的面板可在 **Panels** 菜单打开，已有窗口可通过 **File → Open Config** 重载文件。

## 导航显示

| 内容 | 话题或含义 |
|---|---|
| 蓝色全局路径 | `/plan`，规划器输出 |
| 橙红色局部参考 | `/transformed_global_plan`，控制器截取并转换的参考路径 |
| 橙色标定点 | `/g1_navigation/stations`，保存的名称、位置和朝向 |
| 当前目标 | `/g1_navigation/target_pose`，兼容RViz目标和按名称发送的目标 |
| 相机Image | `/g1_camera/image_raw`，本机转发的最新彩色帧 |
| 代价图 | 障碍和膨胀代价，不等于所有彩色区域都有实体障碍 |

相机Image使用Best Effort、Volatile、深度1。无帧时显示No Image；检查 `camera status`、`camera logs` 及 `/g1_camera/status`。原始画面不叠加地图或路径。

机器人显示依赖定位与TF。未定位或位置不正确时，用 **2D Pose Estimate** 指定实际位置和朝向；用 **2D Goal Pose** 指定目标。

使用 `points teach 点名` 后点击顶部 **Mark Station**（快捷键S）标定，鼠标拖动决定朝向。该工具只发布标定预览，不启动导航；要立即导航仍使用 **2D Goal Pose**。没有该工具时需编译 `g1_navigation` 后重新加载工作空间和配置。

全局代价图、实时密集点云、TF和MPPI候选轨迹默认隐藏，可按需在Displays中启用。局部代价图采用30%不透明度，避免遮住机器人与路线；路径只缓存最新一条。Views中可选地图俯视和机器人跟随视角。目标显示帧率为30 FPS，机器人关节显示上限20 Hz，实际取决于负载；它们与传感器、控制和地图更新频率独立。

部署见 [项目README](../../README.md)，参数见 [配置说明](../README.md)。

机器人上方显示当前导航状态：`NAVIGATING` 为执行或调整中，`WAITING` 为等待通路，`RECOVERING` 为脱困，均未到达；只有收到导航 Action 成功才显示绿色 `ARRIVED`。`CANCELLED` 为取消，`NOT REACHED` 为任务未完成。不要仅凭机器人停住判断已经到达。状态文字复用标定点显示进程，不增加运动控制进程。
