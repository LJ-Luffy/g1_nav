# 操作入口

在项目根目录使用 `start.sh`，它会为运行命令加载 ROS 环境：

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh config` | 生成运行配置 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 启动建图 |
| `bash scripts/start.sh save` | 建图节点运行时导出 PCD 和二维地图 |
| `bash scripts/start.sh navigation` | 启动定位、规划、模拟速度输出，并自动在 RViz 显示相机 |
| `bash scripts/start.sh navigation enable_motion:=true` | 启用实机导航速度输出 |
| `bash scripts/start.sh navigation evaluation:=false` | 临时关闭导航评价，便于同路线对照 |
| `bash scripts/start.sh report [测试目录]` | 从 CSV 重新生成指定或最近一轮评价报告 |
| `bash scripts/start.sh camera setup` | 一次性配置 PC2 相机服务和 SSH 登录 |
| `bash scripts/start.sh camera start` | 远程启动相机，等待电脑收到实际图像 |
| `bash scripts/start.sh camera stop` | 停止 PC2 相机服务 |
| `bash scripts/start.sh camera restart` | 重启相机，重新检查图像 |
| `bash scripts/start.sh camera status` / `camera logs` | 查看 PC2 服务状态或最近日志 |

相机配置见 [config/camera.yaml](../config/camera.yaml)，首次操作见 [项目 README](../README.md#5-相机)。

导航评价默认开启，结束导航后生成项目内 `logs/evaluation/本次测试目录/report.html`。报告和 CSV 的说明见 [导航评价](../logs/evaluation/README.md)。
导航同时启动相机；`navigation camera:=false` 跳过自动启动，`navigation rviz:=false` 也不会启动相机。相机连接失败不阻止导航启动。
相机服务按需启动：关闭导航或电脑终端后继续采集，需要停止时运行 `camera stop`。PC2 关机后停止，下次运行导航或 `camera start` 时重新启动。
独立 `camera` 入口保留，其他项目可直接使用。DDS 类型统一在 `config/hardware.yaml` 的 `dds` 中选择：相机网络接收跟随 `camera`，导航、RViz 与本机图像发布跟随 `navigation`。默认分别为 CycloneDDS、FastDDS。相机继续独立接收，通过 `/g1_camera/image_raw` 向导航 RViz 转发最新帧。

其他项目独立打开 RViz 时，在新终端执行：

```bash
cd ~/g1_nav
source scripts/env.sh camera
export ROS_LOCALHOST_ONLY=0
rviz2
```

添加 Image，选择 `config/camera.yaml` 中的图像话题（默认 `/camera/color/image_raw`），Reliability 设为 Best Effort，Durability 设为 Volatile。上述命令会自动加载所选相机 DDS 和对应的接收配置。服务运行但没有画面时，先用 `camera logs` 查看日志，再用 `camera restart` 重启；`camera start` 和 `camera restart` 都会检查电脑是否收到实际图像。

地图导出的其他模式：

| 参数 | 作用 |
|---|---|
| `save --offline` | 从已正常关闭的数据库和对应 PCD 重新生成二维图 |
| `save --from-pcd` | 只有 PCD 时的备用二维投影；缺少射线扫空证据 |
| `save --cloud-only` | 只导出优化后的三维点云 |

默认读写 `maps/<map_name>/`。可用 `--output-dir`、`--database`、`--pcd` 指定路径，用 `--timeout` 调整在线导出等待时间。完整参数见 `bash scripts/start.sh save --help`。

[internal/](internal/README.md) 保存配置生成、地图导出、里程计转换和机器人接口等实现代码。日常运行使用上面的统一入口。

`env.sh` 用于给当前终端加载项目环境：`source scripts/env.sh` 加载导航 DDS，`source scripts/env.sh camera` 加载相机 DDS。修改 DDS 后的操作见 [配置说明](../config/README.md#dds-选择)。

首次部署见 [项目 README](../README.md)，数据流见 [设计原理](../设计原理.md)。
