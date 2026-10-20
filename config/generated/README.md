# 自动生成的运行配置

在项目根目录执行 `bash scripts/start.sh config`。以下文件自动生成，直接修改会被覆盖，不提交到 Git。

| 文件 | 用途 |
|---|---|
| `MID360_config.json` | 雷达网络 |
| `fastlio.yaml` | FAST-LIO 里程计 |
| `rtabmap_mapping.yaml` | RTAB-Map 建图 |
| `gicp_localization.yaml` | GICP 定位 |
| `nav2.yaml` | 所选全局、局部规划器，代价地图、恢复与速度平滑 |
| `generated_state.json` | 输入和结果摘要，供启动时检查是否过期 |

人工入口为 [hardware.yaml](../hardware.yaml)，固定默认值在 [common.py](../../scripts/internal/common.py)，生成逻辑在 [generate_config.py](../../scripts/internal/generate_config.py)。
