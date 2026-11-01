# Nav2行为树

| 文件 | 用途 |
|---|---|
| [navigate.xml](navigate.xml) | 单目标NavigateToPose任务 |
| [navigate_through_poses.xml](navigate_through_poses.xml) | 多点NavigateThroughPoses任务 |

导航启动时由生成的Nav2配置引用，日常不需要手动加载。修改后重新启动导航；行为树参数生成入口在 [generate_config.py](../../src/g1_nav/configuration/generate_config.py)。

流程包括目标检查、规划/跟踪、数据异常等待、临时堵路等待和持续停滞后的短移脱困。正常跟踪与脱困互斥，最终速度保护持续生效。完整分支、准入条件、距离与时效限制集中在[设计原理：停车、等待与脱困](../../设计原理.md#5-停车等待与脱困)。

日常可在 [hardware.yaml](../hardware.yaml) 修改 `navigation.blocked_wait_timeout`（0为持续等待）与 `enable_backtrack_recovery`（是否允许多方向短移脱困）。`/g1_navigation/recovery_status` 提供恢复状态，RViz及评价报告用于观察；停车不等于到达。
