# 地图目录

每张地图存放在独立子目录中。当前地图为 [room_01/](room_01/README.md)，使用哪张地图由 [config/hardware.yaml](../config/hardware.yaml) 的 `map_name` 决定。

| 文件 | 用途 |
|---|---|
| `map.db` | RTAB-Map 建图数据库，用于继续建图和离线导出 |
| `map.pcd` | 三维点云，供 GICP 定位使用 |
| `map.pgm` | 二维栅格图，供 Nav2 规划使用 |
| `map.yaml` | 二维图的路径、分辨率和坐标原点 |

导航需要同一张地图的 `map.pcd`、`map.pgm` 和 `map.yaml`。`map.db` 不提交到 Git。

在项目根目录执行 `bash scripts/start.sh save`，在线导出到配置指定的地图目录。建图、保存和离线导出步骤见 [项目 README](../README.md)。
