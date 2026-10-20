# 建图与导航启动文件

| 文件 | 启动内容 |
|---|---|
| [mapping.launch.py](mapping.launch.py) | 雷达、FAST-LIO、里程计转换、RTAB-Map 建图和 RViz |
| [navigation.launch.py](navigation.launch.py) | 雷达、FAST-LIO、GICP 定位、Nav2、机器人速度接口、相机自动启动和 RViz |

在项目根目录通过统一入口启动：

```bash
bash scripts/start.sh mapping sigterm_timeout:=60
bash scripts/start.sh navigation
```

导航默认只显示拟发送速度。实机移动使用 `navigation enable_motion:=true`，完整操作步骤见 [项目 README](../README.md)。

两个启动文件都支持 `rviz:=false`。模型与关节反馈可在建图或拟输出检查时通过 `enable_robot_model:=false`、`enable_joint_feedback:=false` 关闭；实机导航需要两者开启，用于过滤摆动肢体的自身回波。机器人模型由 `robot_profile` 选择，默认 `g1_29dof_rev_1_0`。

导航默认并行启动 PC2 相机，在 RViz 左下显示画面；`camera:=false` 跳过自动启动，`rviz:=false` 时也跳过。相机启动失败不终止导航，关闭导航不停止 PC2 相机服务。独立启停命令见 [操作入口](../scripts/README.md)。

共用节点组合在 [scripts/internal/launch_common.py](../scripts/internal/launch_common.py)，节点参数来自 [config/generated/](../config/generated/README.md)。
