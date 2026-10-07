# 点云转换与地图定位

本项目的 ROS 2 C++ 软件包，包含两个节点和一个 MPPI 评分插件：

| 节点 | 用途 |
|---|---|
| `livox_cloud_converter` | 保留原始点云；导航时过滤站立轮廓回波，拟合地面并分别发布障碍标记点和扫空点 |
| `gicp_localizer` | 将当前点云与 `map.pcd` 匹配，发布定位位姿和 `map → odom` TF |
| `G1MotionCritic` | 离目标较远时减少选择过小的平移速度，目标附近停用；由 MPPI 自动加载 |

实现文件见 [src/](src/README.md)，编译方式见 [工作空间说明](../../README.md)。点云转换节点在建图、导航时启动；GICP 定位节点在导航时启动。

参数从 [config/hardware.yaml](../../../config/hardware.yaml) 生成。日常通过 [项目运行入口](../../../scripts/README.md) 启动，无需分别运行这些节点。

导航标记话题为 `/livox/obstacle_marking_points`，地面扫空和看门狗使用 `/livox/obstacle_points`。高度相对当前帧在 `base_link` 中拟合的地面判断；缺少测量时刻的 TF 或可靠地面时，暂停导航点云更新，命令桥按超时停车。原始话题 `/livox/points` 和 FAST-LIO 输入保持原有流程。
