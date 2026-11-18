# 地图导出与扫描导入

把建图记录或外部扫描整理为三维定位图和二维规划图。保存不驱动机器人，会替换所选目录的地图文件；先核对map_name。

| 文件 | 输入 → 输出 |
|---|---|
| [export_map.py](export_map.py) | 在线RTAB-Map、已关闭的数据库或PCD → map.pcd、map.pgm、map.yaml |
| [import_scan.py](import_scan.py) | 305原始扫描及config/scenes/305.yaml → maps/305导出图和校验元数据 |

在**运行建图的电脑、项目根目录**使用 `bash scripts/start.sh save`；保持建图运行、机器人停稳，保存成功后才退出建图。离线二维重导用save --offline，仿真使用simulation save。完整模式、前置条件、输出与地图绑定见 [地图README](../../../maps/README.md)。

导出先暂存、核对再替换，原始数据库和扫描需保留。多帧占据证据、逐批点云加权及质量边界见 [建图与地图导出](../../../设计原理.md#1-建图与地图导出)。修改地图后重新标定点位，开发重建记录放logs/development。
