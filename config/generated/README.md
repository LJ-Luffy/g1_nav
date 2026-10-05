# 自动生成的运行配置

在项目根目录执行以下命令，根据 [hardware.yaml](../hardware.yaml) 和 [robot_models.yaml](../robot_models.yaml) 生成本机配置：

```bash
bash scripts/start.sh config
```

| 文件 | 用途 |
|---|---|
| `MID360_config.json` | Livox 雷达网络配置 |
| `fastlio.yaml` | FAST-LIO 里程计参数 |
| `rtabmap_mapping.yaml` | RTAB-Map 建图参数 |
| `gicp_localization.yaml` | GICP 三维地图定位参数 |
| `nav2.yaml` | Nav2 地图、规划、控制和行为树参数 |
| `generated_state.json` | 源配置摘要，用于检查配置是否需要重新生成 |

日常修改源 YAML，然后重新执行生成命令。上表六个文件会被覆盖，不提交到 Git；本 README 保留。更多说明见 [上级目录](../README.md)。
