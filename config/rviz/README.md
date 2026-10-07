# RViz 显示配置

| 文件 | 用途 |
|---|---|
| [mapping.rviz](mapping.rviz) | 建图时显示点云、地图、机器人模型和 TF |
| [navigation.rviz](navigation.rviz) | 导航时显示地图、定位、路径和代价地图 |

`bash scripts/start.sh mapping` 和 `bash scripts/start.sh navigation` 会自动选择对应配置。两种配置的固定坐标系均为 `map`。

默认左侧只显示 Displays，右侧地图约占窗口宽度的四分之三。Selection、Tool Properties、Views、Time 默认隐藏，可从 **Panels** 菜单重新打开。拖动左侧栏与地图之间的分隔线可调整比例，按 **Ctrl+S** 保存布局。

已经打开的 RViz 可以通过 **File → Open Config** 重新加载对应 `.rviz` 文件；修改文件不会自动改变当前窗口布局。

导航时用 **2D Pose Estimate** 设置当前位置，用 **2D Goal Pose** 设置目标点。部署和实机运行步骤见 [项目 README](../../README.md)，参数说明见 [上级目录](../README.md)。

导航默认显示静态地图、局部代价地图、经过地面过滤的障碍点、机器人和路径，采用较高的俯视角度。全局代价地图、TF 标记、`MPPI candidate trajectories` 默认关闭，需要检查时在 Displays 中勾选；服务器仍按原配置运行。

导航 RViz 目标显示帧率为 30 FPS，实际帧率取决于运行负载。显示帧率与雷达频率、代价地图更新频率、控制器频率是不同参数。代价地图的彩色区域包含障碍与膨胀余量，不等于每个位置都有真实物体。
