# 操作入口

在项目根目录使用 `start.sh`，它会为运行命令加载 ROS 环境：

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh config` | 生成运行配置 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 启动建图 |
| `bash scripts/start.sh save` | 建图节点运行时导出 PCD 和二维地图 |
| `bash scripts/start.sh navigation` | 启动定位、规划、模拟速度输出，并自动在 RViz 显示相机 |
| `bash scripts/start.sh navigation enable_motion:=true` | 启用实机导航速度输出 |
| `bash scripts/start.sh camera setup` | 一次性配置 PC2 相机服务和 SSH 登录 |
| `bash scripts/start.sh camera start` | 远程启动相机，等待电脑收到实际图像 |
| `bash scripts/start.sh camera stop` | 停止 PC2 相机服务 |
| `bash scripts/start.sh camera restart` | 重启相机，重新检查图像 |
| `bash scripts/start.sh camera status` / `camera logs` | 查看 PC2 服务状态或最近日志 |

相机配置见 [config/camera.yaml](../config/camera.yaml)，首次操作见 [项目 README](../README.md#5-相机)。
导航同时启动相机；`navigation camera:=false` 跳过自动启动，`navigation rviz:=false` 也不会启动相机。相机连接失败不阻止导航启动。
相机服务按需启动：关闭导航或电脑终端后继续采集，需要停止时运行 `camera stop`。PC2 关机后停止，下次运行导航或 `camera start` 时重新启动。
独立 `camera` 入口保留，其他项目可直接使用。相机和导航 RViz 使用 CycloneDDS；建图和导航计算节点沿用原配置。

其他项目独立打开 RViz 时，在新终端执行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
rviz2
```

添加 Image，选择 `config/camera.yaml` 中的图像话题（默认 `/camera/color/image_raw`），Reliability 设为 Best Effort，Durability 设为 Volatile。若配置了自定义 `cyclonedds_uri`，将上面的 `unset` 改为导出该配置。服务运行但没有画面时，先用 `camera logs` 查看日志，再用 `camera restart` 重启；`camera start` 和 `camera restart` 都会检查电脑是否收到实际图像。

地图导出的其他模式：

| 参数 | 作用 |
|---|---|
| `save --offline` | 从已正常关闭的数据库和对应 PCD 重新生成二维图 |
| `save --from-pcd` | 只有 PCD 时的备用二维投影；缺少射线扫空证据 |
| `save --cloud-only` | 只导出优化后的三维点云 |

默认读写 `maps/<map_name>/`。可用 `--output-dir`、`--database`、`--pcd` 指定路径，用 `--timeout` 调整在线导出等待时间。完整参数见 `bash scripts/start.sh save --help`。

[internal/](internal/README.md) 保存配置生成、地图导出、里程计转换和机器人接口等实现代码。日常运行使用上面的统一入口。

`env.sh` 用于给当前终端加载项目环境：`source scripts/env.sh`。

首次部署见 [项目 README](../README.md)，数据流见 [设计原理](../设计原理.md)。
