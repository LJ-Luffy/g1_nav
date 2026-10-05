# RViz 显示配置

| 文件 | 用途 |
|---|---|
| [mapping.rviz](mapping.rviz) | 建图时显示点云、地图、机器人模型和 TF |
| [navigation.rviz](navigation.rviz) | 导航时显示地图、定位、路径和代价地图 |

`bash scripts/start.sh mapping` 和 `bash scripts/start.sh navigation` 会自动选择对应配置。两种配置的固定坐标系均为 `map`。

导航时用 **2D Pose Estimate** 设置当前位置，用 **2D Goal Pose** 设置目标点。部署和实机运行步骤见 [项目 README](../../README.md)，参数说明见 [上级目录](../README.md)。
