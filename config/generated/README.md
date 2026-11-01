# 自动生成的运行配置

这里是节点实际读取的参数。请修改 [hardware.yaml](../hardware.yaml)，再从项目根目录运行 `bash scripts/start.sh config`，并重启相应程序。直接修改这里会被覆盖，生成文件不提交Git。

| 文件 | 用途 |
|---|---|
| `MID360_config.json` | 雷达与电脑网络 |
| `fastlio.yaml` | FAST-LIO里程计 |
| `rtabmap_mapping.yaml` | RTAB-Map建图 |
| `gicp_localization.yaml` | GICP定位 |
| `nav2.yaml` | 规划器、控制器、地图层、行为服务器及速度平滑 |
| `generated_state.json` | 生成输入与结果摘要，供启动时检查过期 |

固定默认值在 [common.py](../../src/g1_nav/configuration/common.py)，生成逻辑在 [generate_config.py](../../src/g1_nav/configuration/generate_config.py)。文件缺失或提示过期时重新执行config；不要手工改摘要绕过检查。上级入口见[配置说明](../README.md)。
