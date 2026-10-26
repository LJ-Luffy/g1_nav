# 地图目录

每张地图存放在独立子目录中。当前地图为 [room_01/](room_01/README.md)，使用哪张地图由 [config/hardware.yaml](../config/hardware.yaml) 的 `map_name` 决定。

| 文件 | 用途 |
|---|---|
| `map.db` | RTAB-Map 建图数据库，用于继续建图和离线导出 |
| `map.pcd` | 优化关键帧原始三维扫描拼接的点云，供 GICP 定位使用，独立于二维障碍高度 |
| `map.pgm` | 二维栅格图，供 Nav2 规划使用 |
| `map.yaml` | 二维图的路径、分辨率和坐标原点 |
| `stations.yaml` | 在该地图上标定的点名、位置、朝向，供反复导航 |

导航需要同一张地图的 `map.pcd`、`map.pgm` 和 `map.yaml`。`map.db` 不提交到 Git。

标定点绑定二维图内容、坐标原点与三维定位图。改地图后不会继续盲用旧点；先备份旧 `stations.yaml`，再用 `points teach` 或 `points capture` 重新标定。临时锁文件以点开头，不是地图数据。

仿真默认也用实际传感器建图，保存在 `gazebo_normal`、`gazebo_complex`、`mujoco_normal`、`mujoco_complex`，不用实机的 `room_01`。`simulation.json` 记录场景、导出参数和文件校验；场景或静态建图参数变化时需重建，不会自动换成几何先验。

在项目根目录执行 `bash scripts/start.sh save`，在线导出到配置指定的地图目录。建图、保存和离线导出步骤见 [项目 README](../README.md)。

二维导出从每帧记录重新拟合局部地面，核对多帧障碍与扫空证据；不按黑点大小直接删除物体。旧占用只有被实际观测否定且没有其他障碍支持时才清除。`save --offline` 不覆盖原始数据库和三维 PCD。

所有结果先写入临时目录，通过后才替换正式文件；导出失败不会留下新 PCD 配旧二维图。可靠地面不足 80% 关键帧，或在线导出期间优化位姿变化时，会停止并保留原地图；后者请让机器人站稳后重试 `save`。

若现场确认某个黑点确实为空地，可在建图停止后执行：

```bash
bash scripts/start.sh save --offline --confirm-free X Y
```

`X Y` 是该点的 `map` 坐标，一次只确认一个栅格，可重复传入。确认记录保存在已有的 `map.yaml`，仅绑定同次建图记录、地图坐标和高度范围；新建图不沿用。缺少足够复扫时，程序无法保证将静止的人与固定物体自动分开，仍需人离开后补扫或现场核对。
