# 启动编排

| 文件 | 启动内容 |
|---|---|
| [mapping.launch.py](mapping.launch.py) | 雷达、FAST-LIO、里程计转换、RTAB-Map、模型及RViz |
| [navigation.launch.py](navigation.launch.py) | 雷达、FAST-LIO、GICP、Nav2、速度接口、模型、相机及RViz |
| [simulation.launch.py](simulation.launch.py) | 共用仿真准备、Gazebo/MuJoCo后端、定位、Nav2与评价 |

从项目根目录使用统一入口，不必手动source多个环境：

```bash
bash scripts/start.sh mapping sigterm_timeout:=60
bash scripts/start.sh navigation
# 实机要移动时使用：
bash scripts/start.sh navigation enable_motion:=true
```

## 常用参数

| 参数 | 适用入口与效果 |
|---|---|
| `rviz:=false` | 建图/导航：不开RViz |
| `enable_motion:=true` | 导航：允许输出实机运动；默认false |
| `camera:=false` | 导航：跳过相机启动；rviz关闭时也不启动相机 |
| `evaluation:=false` | 导航：不记录评价 |
| `evaluation_dir:=logs/development` | 导航：开发复测专用输出位置 |
| `robot_profile:=g1_29dof_rev_1_0` | 建图/导航：机器人模型，默认此型号 |
| `enable_robot_model:=false` / `enable_joint_feedback:=false` | 仅建图或拟输出诊断时可关闭；实机运动需开启以过滤自身回波 |

相机启动失败不终止导航，退出导航不停止PC2采集。完整实机操作见[主README](../../../README.md#4-实机导航)，仿真入口位于 [simulation/](../simulation/README.md)。共用节点在 [launch_common.py](launch_common.py)，运行参数来自 [config/generated/](../../../config/generated/README.md)，数据关系见[设计原理](../../../设计原理.md)。
