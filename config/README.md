# 配置说明

日常调整从 [hardware.yaml](hardware.yaml) 开始。修改后在项目根目录执行：

```bash
bash scripts/start.sh config
```

| 文件或目录 | 用途 |
|---|---|
| `hardware.yaml` | 网络、雷达外参、机器人轮廓、速度、地图和定位参数 |
| `robot_models.yaml` | G1 模型和关节反馈配置 |
| [bt/](bt/README.md) | 单目标点和多目标点导航行为树 |
| [rviz/](rviz/README.md) | 建图、导航显示配置 |
| [generated/](generated/README.md) | 自动生成的运行配置；直接修改会在重新生成时被覆盖 |

常用参数：

| 参数 | 含义 |
|---|---|
| `map_name` | 读写 `maps/<map_name>/` 中的地图 |
| `max_forward_speed`、`max_lateral_speed`、`max_yaw_speed` | 速度上限 |
| `footprint`、`inflation_radius` | 机器人轮廓和障碍通行余量 |
| `navigation` | 到达位置和朝向的容差 |
| `static_map` | 二维地图导出过滤；部分参数用于纯 PCD 备用投影 |
| `gicp` | 三维地图定位参数 |

默认二维地图为 RTAB-Map 的 5 cm 射线栅格加多帧稳定障碍。`static_map.resolution` 是纯 PCD 备用投影的分辨率。

`generated/` 中的六个文件分别供 Livox、FAST-LIO、RTAB-Map、GICP、Nav2 使用，以及记录源配置摘要。它们由生成器重建，不提交到 Git。

部署和运行步骤见 [项目 README](../README.md)。
