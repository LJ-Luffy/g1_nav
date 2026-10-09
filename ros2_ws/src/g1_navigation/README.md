# 点云、定位与行走控制

本项目的 ROS 2 C++ 软件包，包含两个节点和两个导航插件：

| 节点或插件 | 用途 |
|---|---|
| `livox_cloud_converter` | 保留原始点云；导航时过滤站立轮廓回波，拟合地面并分别发布障碍标记点和扫空点 |
| `gicp_localizer` | 将当前点云与 `map.pcd` 匹配，发布定位位姿和 `map → odom` TF |
| `G1MotionCritic` | 减少无效低速和无必要的横移，允许有效转身；目标附近保留微调 |
| `G1HeadingController` | 大角度先对齐路线；检查转动轮廓和减速位移，正常行走及绕障由 MPPI 负责 |

实现文件见 [src/](src/README.md)，编译方式见 [工作空间说明](../../README.md)。点云转换节点在建图、导航时启动；GICP 定位节点在导航时启动。

参数从 [config/hardware.yaml](../../../config/hardware.yaml) 生成。日常通过 [项目运行入口](../../../scripts/README.md) 启动，无需分别运行这些节点。

`critics.xml` 注册 MPPI 评分插件，`controllers.xml` 注册朝向控制器。`navigation.natural_walking: false` 恢复原来的全向行走偏好；插件均随本包编译安装。

导航标记话题为 `/livox/obstacle_marking_points`，地面扫空和看门狗使用 `/livox/obstacle_points`。高度相对当前帧在 `base_link` 中拟合的地面判断；缺少测量时刻的 TF 或可靠地面时，暂停导航点云更新，命令桥按超时停车。原始话题 `/livox/points` 和 FAST-LIO 输入保持原有流程。
