# room_01 地图

这是 `map_name: room_01` 使用的地图目录。

`map.pcd` 用于三维定位，`map.pgm` 与 `map.yaml` 用于二维导航，`map.db` 保存建图记录。文件作用见 [地图目录说明](../README.md)。

在项目根目录执行 `bash scripts/start.sh save` 会更新当前配置指定的地图。要保存另一张地图，先修改 [hardware.yaml](../../config/hardware.yaml) 的 `map_name`，再执行 `bash scripts/start.sh config`。

部署、建图和导航步骤见 [项目 README](../../README.md)。
