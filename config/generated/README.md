# 生成的运行配置

节点读取本目录中的参数。常规文件由 `bash scripts/start.sh config` 生成，输入为 [hardware.yaml](../hardware.yaml)、项目默认值和上游模板；无线XML由 `wireless configure` 单独生成。

| 文件 | 读取者 / 用途 |
|---|---|
| `MID360_config.json` | Livox驱动：雷达与导航机器网络 |
| `fastlio.yaml` | FAST-LIO里程计 |
| `rtabmap_mapping.yaml` | RTAB-Map建图 |
| `gicp_localization.yaml` | GICP地图定位 |
| `nav2.yaml` | 规划、控制、地图层、行为服务器和速度平滑 |
| `generated_state.json` | 记录生成输入、输出和地图分辨率摘要，供启动时检查 |
| `cyclonedds_wireless.xml` | 无线两端通信；由wireless configure生成 |

在**运行导航的电脑、项目根目录**修改hardware并执行config，再重启建图或导航。PC2在容器内执行；生成只写文件，不驱动机器人。文件缺失或过期时重新生成，不手工改参数或摘要绕过校验。本目录生成文件不提交Git。

[配置用法](../README.md) · [生成器](../../src/g1_nav/configuration/generate_config.py) · [无线操作](../../docs/G1_PC2用户使用.md)
