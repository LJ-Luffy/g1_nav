# 地图与标定点

每张地图单独存放。实机由 `config/hardware.yaml` 的 `map_name` 选择；仿真按后端和场景选择，不能混用。

| 目录 | 用途 |
|---|---|
| [room_01/](room_01/README.md) | 已保存的实机场地 |
| [gazebo_normal/](gazebo_normal/README.md) / [gazebo_complex/](gazebo_complex/README.md) | Gazebo普通 / 复杂实验室 |
| [mujoco_normal/](mujoco_normal/README.md) / [mujoco_complex/](mujoco_complex/README.md) | MuJoCo普通 / 复杂实验室 |

## 一张地图包含什么

| 文件 | 用途 |
|---|---|
| `map.db` | RTAB-Map原始建图记录，供重导出使用，不提交Git |
| `map.pcd` | 三维点云，供GICP定位 |
| `map.pgm` | 二维占据图，供Nav2规划 |
| `map.yaml` | 二维图路径、分辨率和地图原点 |
| `stations.yaml` | 用户标定的点名、位置和朝向，可选 |
| `simulation.json` | 仿真场景、地图校验及可用的真值对应，仅仿真地图 |

导航需同一次导出的PCD、PGM与YAML。换场地时新建 `map_name`；导出到同名目录会替换相应文件，需保留旧版时先自行备份。

## 保存与重新导出

以下命令从项目根目录执行。实机建图步骤见[主README](../README.md#3-建图与保存)，仿真使用专用保存命令。

| 命令 | 条件与结果 |
|---|---|
| `bash scripts/start.sh save` | 实机建图仍运行，停稳后同时导出三维、二维图 |
| `bash scripts/start.sh save --offline` | 建图已退出且有map.db，重新生成二维图，不改PCD和数据库 |
| `bash scripts/start.sh save --cloud-only` | 在线仅导出三维PCD |
| `bash scripts/start.sh save --from-pcd` | 缺少数据库时的备用二维投影，缺少多帧扫空证据 |
| `bash scripts/start.sh simulation save` | 当前仿真建图仍运行时，保存该后端、场景地图 |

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
