# 地图导出

[export_map.py](export_map.py) 保存定位PCD、二维占据栅格和地图元数据，也支持退出建图后从RTAB-Map数据库重导二维地图。

三维导出分批合并优化关键帧，并保留体素内的累计点数，使逐批合并与一次合并得到相同的质心；算法依据与地图精度的验证边界见[设计原理](../../../设计原理.md#1-建图与地图导出)。

在导航电脑的项目根目录使用 `bash scripts/start.sh save`；输入为当前建图数据或已有数据库，输出位于 `maps/<map_name>/`。保存不会驱动机器人，但可能覆盖当前地图，先核对hardware中的地图名。实机步骤、离线选项及点位失效规则见[地图说明](../../../maps/README.md)。仿真使用 `bash scripts/start.sh simulation save`，见[仿真建图](../simulation/README.md#建图与保存)。

[import_scan.py](import_scan.py)整理扫描器PCD的坐标和显式清理范围；305布局及测量依据在[config/scenes/305.yaml](../../../config/scenes/305.yaml)。
