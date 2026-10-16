# RViz 显示配置

| 文件 | 用途 |
|---|---|
| [mapping.rviz](mapping.rviz) | 建图时显示点云、地图、机器人模型和 TF |
| [navigation.rviz](navigation.rviz) | 导航时显示原始相机画面、地图、定位、路径和代价地图 |

`bash scripts/start.sh mapping` 和 `bash scripts/start.sh navigation` 会自动选择对应配置。两种配置的固定坐标系均为 `map`。

建图左侧为 Displays，右侧地图约占四分之三。导航左上为 Displays、左下为放大的 Front camera，右侧地图约占 60%；在默认窗口中相机画面约为 540×300 像素。Selection、Tool Properties、Views、Time 默认隐藏，可从 **Panels** 菜单重新打开。拖动分隔线可调整比例，按 **Ctrl+S** 保存布局。

导航自动启动 PC2 相机，独立接收进程订阅 [camera.yaml](../camera.yaml) 指定的话题，将最新原始帧转发到本机 `/g1_camera/image_raw`。DDS 类型在 [hardware.yaml](../hardware.yaml) 统一选择：接收端跟随 `dds.camera`，本机发布端和 RViz 跟随 `dds.navigation`；默认分别为 CycloneDDS、FastDDS。导航 launch 自动重映射 Image。Image 保持 Best Effort、Volatile 和深度 1。这里显示原始彩色画面，不叠加地图或路径；未收到帧时显示 No Image。停帧状态通过 `/g1_camera/status` 和接收进程日志报告。

已经打开的 RViz 可以通过 **File → Open Config** 重新加载对应 `.rviz` 文件；修改文件不会自动改变当前窗口布局。

导航时用 **2D Pose Estimate** 设置当前位置，用 **2D Goal Pose** 设置目标点。部署和实机运行步骤见 [项目 README](../../README.md)，参数说明见 [上级目录](../README.md)。

导航默认显示静态地图、局部代价地图、经过地面过滤的障碍点、机器人和路径，采用较高的俯视角度。全局代价地图、TF 标记、`MPPI candidate trajectories` 默认关闭，需要检查时在 Displays 中勾选；服务器仍按原配置运行。

导航 RViz 目标显示帧率为 30 FPS，实际帧率取决于运行负载。显示帧率与雷达频率、代价地图更新频率、控制器频率是不同参数。代价地图的彩色区域包含障碍与膨胀余量，不等于每个位置都有真实物体。
