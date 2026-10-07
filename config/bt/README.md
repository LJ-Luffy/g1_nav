# 导航行为树

Nav2 用这些 XML 文件组织路径规划和路径跟随。

| 文件 | 用途 |
|---|---|
| [navigate.xml](navigate.xml) | 导航到单个目标点 |
| [navigate_through_poses.xml](navigate_through_poses.xml) | 依次经过多个目标点 |

配置生成器将这里的文件路径写入 `config/generated/nav2.yaml`，导航启动时自动加载。

规划或路径跟随失败时，先结束当前控制，刷新全局和局部代价地图的观测并等待 1 秒，再重新规划；每个任务最多重试一次，仍失败则结束。静态地图文件和静态层保留，下一次控制仍检查实时障碍和数据有效性。

默认无进展等待为 6 秒，平移和原地转向都计入进展，避免正常调整目标朝向时触发恢复。等待时间在 `hardware.yaml` 的 `navigation.progress_timeout` 中调整。

多点导航每秒重新规划前，按目标顺序移除距离 `base_footprint` 不超过 0.5 米的中间点，避免再次规划回已经过的点。最后一个目标点始终保留，由原有位置和朝向容差判断到达；中间点不要求停车。

目标到达容差、速度和障碍余量在 [hardware.yaml](../hardware.yaml) 中调整。配置入口见 [上级目录说明](../README.md)。
