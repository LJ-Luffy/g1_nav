# room_01实机地图

这是实机场地地图，不用于Gazebo或MuJoCo。`map.pcd` 供定位，`map.pgm` 与 `map.yaml` 供二维规划；本机保留的 `map.db` 供重新导出，用户标定点在 `stations.yaml`（如已创建）。

使用时，将 `config/hardware.yaml` 的 `map_name` 设为 `room_01`，在项目根目录执行：

```bash
bash scripts/start.sh config
bash scripts/start.sh navigation
# 确认定位正常、需要实机运动时，退出上面的检查再启动：
bash scripts/start.sh navigation enable_motion:=true
```

地图仅适用于对应场地及坐标。重新导出、切换地图与点位备份见[地图目录说明](../README.md)，建图见[项目README](../../README.md#3-建图与保存)。
