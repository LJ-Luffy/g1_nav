# room_01实机地图

保存已有实机场地的导航数据，名称由hardware的map_name选择。room_01只是地图名称，使用前需在现场核对空间和定位，不能据目录名判断适用场地。

| 文件 | 用途 |
|---|---|
| `map.pcd` | GICP三维定位图 |
| `map.pgm` / `map.yaml` | Nav2二维地图和坐标定义 |
| `map.db` | 本地建图原始记录，供重新导出，不提交Git |
| `stations.yaml` | 按需保存的标定点；没有此文件时先标定 |

在**运行导航的电脑、项目根目录**将hardware设置为 `map_name: room_01`，然后执行：

```bash
bash scripts/start.sh config
bash scripts/start.sh navigation
```

默认不发实机运动速度。核对定位后，按 [实机导航](../../README.md#4-实机导航)切换到允许运动的启动方式；PC2使用 [无线指南](../../docs/G1_PC2用户使用.md)。在启动导航的终端Ctrl+C结束并等待报告。

新场地使用新地图名，避免覆盖。地图保存、离线重导和点位失效规则统一见 [地图说明](../README.md)。原始数据库和用户测试结果按 [日志与数据约定](../../logs/README.md)保留。
