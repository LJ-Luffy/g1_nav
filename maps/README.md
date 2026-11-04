# 地图与标定点

每张地图单独存放。实机由 `config/hardware.yaml` 的 `map_name` 选择；仿真按场景选择，Gazebo和MuJoCo共用同一份地图。实机与仿真地图分开。

| 目录 | 用途 |
|---|---|
| [room_01/](room_01/README.md) | 已保存的实机场地 |
| [305/](305/README.md) | 扫描原件、实机305导航地图、实测场景布局 |
| [simulation_305/](simulation_305/README.md) | 两后端共用的305传感器SLAM地图 |
| [simulation_normal/](simulation_normal/README.md) | 普通实验室，两引擎共享 |
| [simulation_complex/](simulation_complex/README.md) | 复杂实验室，两引擎共享 |

## 一张地图包含什么

| 文件 | 用途 |
|---|---|
| `map.db` | RTAB-Map建图过程，可重新导出地图；日常导航及已保存的仿真真值评价不读取它，不提交Git |
| `map.pcd` | 三维点云，供GICP定位 |
| `map.pgm` | 二维占据图，供Nav2规划 |
| `map.yaml` | 二维图路径、分辨率和地图原点 |
| `stations.yaml` | 用户标定的点名、位置和朝向，可选 |
| `simulation.json` | 仿真场景、地图校验及可用的真值对应，仅仿真地图 |

`map.db`不是场景模型或导航路线。删掉它不会影响现有导航；但会失去从这次建图记录重新导图的能力，只能重新建图。仿真可从场景重新建图；实机数据库应作为原始采集记录保留。

导航需同一次导出的PCD、PGM与YAML。305扫描地图不含数据库，直接使用实测PCD定位；重导出使用 `simulation scan`，无需伪造map.db。换场地时新建 `map_name`；导出到同名目录会替换相应文件，需保留旧版时先自行备份。

## 保存与重新导出

以下命令从项目根目录执行。实机建图步骤见[主README](../README.md#3-建图与保存)，仿真使用专用保存命令。

| 命令 | 条件与结果 |
|---|---|
| `bash scripts/start.sh save` | 实机建图仍运行，停稳后同时导出三维、二维图 |
| `bash scripts/start.sh save --offline` | 建图已退出且有map.db，重新生成二维图，不改PCD和数据库 |
| `bash scripts/start.sh save --cloud-only` | 在线仅导出三维PCD |
| `bash scripts/start.sh save --from-pcd` | 缺少数据库时的备用二维投影，缺少多帧扫空证据 |
| `bash scripts/start.sh simulation save` | 当前仿真建图仍运行时，保存当前场景的共享地图 |

导出先检查临时结果再替换正式文件，失败保留旧地图；这不等于保存了可长期找回的历史版本。完整参数见 `bash scripts/start.sh save --help`，筛选算法及高度范围见[设计原理](../设计原理.md#1-建图与地图导出)。

现场确认某个黑点为空地时，可在实机建图退出后运行：

```bash
bash scripts/start.sh save --offline --confirm-free X Y
```

`X Y` 是map坐标（米），一次确认一个栅格，可重复传入。确认记录写入map.yaml，只适用于同次建图及对应高度范围。不要据截图批量删除可能的真实障碍；人离开后补扫也能提供清除证据。

## 标定点与地图绑定

`stations.yaml` 保存的是这张地图上的位置与朝向。点位绑定二维图、坐标原点和三维定位图；重建或修改地图后校验不符会拒绝复用，需重新标定。

以room_01为例，先把旧文件改名备份，再重新 `teach` 或 `capture`：

```bash
mv maps/room_01/stations.yaml maps/room_01/stations.backup_$(date +%Y%m%d_%H%M%S).yaml
bash scripts/start.sh points capture home
bash scripts/start.sh points teach bench_a
```

仅复制备份、保留旧 `stations.yaml` 不会解除旧地图绑定。标点前先启动对应地图导航；仿真命令需加 `--simulation`。选点与往返例子见[主README](../README.md#5-保存和使用标定点)。

PC2机载建图的配网、在线保存顺序和两端地图同步命令见[无线使用说明：建图](../docs/G1_PC2用户使用.md#5-建图两端保存地图切换地图)。两端保存同一次导出的PCD、二维图和YAML，数据库在建图正常退出后再复制。
