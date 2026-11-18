# RViz布局

| 文件 | 用途 |
|---|---|
| [mapping.rviz](mapping.rviz) | 建图点云、地图、机器人模型和TF |
| [navigation.rviz](navigation.rviz) | 相机、地图、定位、当前路线与代价图 |

在**显示所在电脑、项目根目录**通过建图/导航入口自动加载对应文件，Fixed Frame为 `map`。PC2远程显示使用 `wireless view` 或 `wireless view --mapping`，完整步骤见 [用户指南](../../docs/G1_PC2用户使用.md)。导航左侧为相机、右侧为地图，拖动分隔线调整大小；Ctrl+S保存当前显示配置。布局文件只改变界面，不改变导航参数。可通过 **File → Open Config** 重载，关闭的面板在 **Panels** 中打开。

## 显示与工具

| 显示/工具 | 用途或话题 |
|---|---|
| 全局路径 | `/plan`，当前规划器输出 |
| 局部参考 | `/transformed_global_plan`，控制器使用的参考路径 |
| 标定点 | `/g1_navigation/stations`，点名、位置和朝向 |
| 当前目标 | `/g1_navigation/target_pose` |
| 相机Image | `/g1_camera/image_raw`，本机转发帧；Best Effort、Volatile、深度1 |
| 代价图 | 障碍及周围绕行代价，所有彩色部分不都代表实体障碍 |
| 2D Pose Estimate | 拖出机器人当前实际位置和朝向，修正定位初值 |
| 2D Goal Pose | 拖出目标位置和朝向，发送导航目标 |
| Mark Station（S） | 配合 `points teach 点名` 保存点位，不启动运动 |

不展示已走轨迹，路径仅保留最新一条。全局代价图、密集点云、TF与MPPI候选轨迹默认隐藏，需诊断时在Displays勾选。Views可切换俯视和跟随视角，目标显示帧率30 FPS，实际取决于负载。

## 机器人停住时看什么

- **NAVIGATING**：仍在行进或调整；**WAITING**：等通路；**RECOVERING**：脱困。
- 只有收到导航成功才显示绿色 **ARRIVED**；**CANCELLED** 为取消，**NOT REACHED** 为未完成。
- 模型缺失先看Global Status、定位及TF。相机No Image时执行 `camera status`、`camera logs`，并检查 `/g1_camera/status`。
- 没有Mark Station时，[编译g1_navigation](../../docs/build.md#编译)，重新启动并加载工作空间。

退出完整导航请在启动导航的终端Ctrl+C；无线view的Ctrl+C只关闭本机查看窗口，PC2导航继续运行。

实机操作见[主README](../../README.md#4-实机导航)，显示话题的模块来源见[设计原理](../../设计原理.md#8-标定点与显示)。

导航中的绿色轮廓是规划保护范围，包含边距，不是机器人外壳。当前二维规划名义框20×45 cm，加入6 cm圆角保护边距后外包约32×57 cm；实物外观由Unitree G1模型显示。名义框不是所有步态、所有高度的肢体占用保证。
