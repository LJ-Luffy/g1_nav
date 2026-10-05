# 操作入口

在项目根目录使用 `start.sh`，它会为运行命令加载 ROS 环境：

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh config` | 生成运行配置 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 启动建图 |
| `bash scripts/start.sh save` | 建图节点运行时导出 PCD 和二维地图 |
| `bash scripts/start.sh navigation` | 启动定位、规划和模拟速度输出 |
| `bash scripts/start.sh navigation enable_motion:=true` | 启用实机导航速度输出 |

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
