# 点云转换与地图定位

本项目的 ROS 2 C++ 软件包，包含两个节点：

| 节点 | 用途 |
|---|---|
| `livox_cloud_converter` | 将 Livox 点云转成标准 PointCloud2，供实时障碍检测使用 |
| `gicp_localizer` | 将当前点云与 `map.pcd` 匹配，发布定位位姿和 `map → odom` TF |

实现文件见 [src/](src/README.md)，编译方式见 [工作空间说明](../../README.md)。点云转换节点在建图、导航时启动；GICP 定位节点在导航时启动。

参数从 [config/hardware.yaml](../../../config/hardware.yaml) 生成。日常通过 [项目运行入口](../../../scripts/README.md) 启动，无需分别运行这些节点。
