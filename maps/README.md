# 地图与标定点

每张地图单独保存，实机由 `config/hardware.yaml` 的 `map_name` 选择，仿真按scene选择。导航使用同一次导出的三维、二维地图；MuJoCo 每场景使用一份仿真地图，实机与仿真点位不能互换。

| 目录 | 用途 |
|---|---|
| [room_01/](room_01/README.md) | 已保存的实机场地；以现场核对为准 |
| [305/](305/README.md) | 扫描原件及实机305地图；仿真布局另在config/scenes |
| [simulation_normal/](simulation_normal/README.md) | 普通实验室共享几何校准图 |
| [simulation_complex/](simulation_complex/README.md) | 复杂实验室共享几何校准图 |
| [simulation_305/](simulation_305/README.md) | 305共享几何校准图，与实机305坐标不同 |

## 一张地图包含什么

| 文件 | 输入 / 使用方式 |
|---|---|
| `map.pcd` | 优化后的三维点云，供GICP定位 |
| `map.pgm` + `map.yaml` | 二维占据图及图片路径、分辨率、原点，供Nav2规划 |
| `map.db` | RTAB-Map原始采集与位姿图，供重导出；日常导航不读取，不提交Git |
| `stations.yaml` | 用户保存的位置和朝向，可选，与地图校验值绑定 |
| `.localization_pose.json` | 实机最近一次已验证定位猜测，自动更新；恢复时仍需当前雷达验证 |
| `simulation.json` | 仅仿真：场景、文件校验和可用的真值坐标参考 |
| `map_metadata.json` | 305扫描导出：原件校验、坐标转换和清理范围 |

305由合并扫描导出，没有RTAB-Map数据库也可定位。普通实机建图需保留map.db，否则失去从本次原始记录重新导图的能力。不要从其他场地拼配同名PCD、图片和YAML。

## 保存与重新导出

以下在**运行建图的电脑、项目根目录**执行，不驱动机器人；会替换选定目录的对应地图文件。新场地先修改map_name并执行config，再按 [主README](../README.md#3-建图与保存)建图。

| 命令 | 前置条件与结果 |
|---|---|
| `bash scripts/start.sh save` | 实机建图仍运行、机器人停稳；保存三维和二维图，成功后再退出建图 |
| `bash scripts/start.sh save --offline` | 建图已正常退出、有map.db；只重导二维图，不修改PCD或数据库 |
| `bash scripts/start.sh save --cloud-only` | 实机建图仍运行；仅导出优化后三维PCD |
| `bash scripts/start.sh save --from-pcd` | 缺少数据库时的备用二维投影，缺少逐帧扫空证据 |
| `bash scripts/start.sh simulation save` | 仿真建图仍运行、停稳后保存当前场景共享图；成功后再退出 |
| `bash scripts/start.sh simulation scan` | 退出导航和仿真后，按原始扫描及布局重导实机305地图 |

保存先暂存并核对结果，再替换正式文件，普通导出错误会保留旧图。成功更新并校验后，清理临时旧图备份及重复大文件，保留原始扫描、当前地图、测试记录和必要校验信息。不要把临时备份当成长期版本库。

当前仿真图的几何校准来源记录在simulation.json，原始数据库完整保留；只重导出某一个文件会破坏地图配套校验。校准图的用途见[地图来源与精度边界](../src/g1_nav/simulation/README.md#地图来源与精度边界)，不用于评价纯SLAM建图精度。

更多参数使用 `bash scripts/start.sh save --help`；筛选算法见 [建图与地图导出](../设计原理.md#1-建图与地图导出)。

### 人工确认空地

只在现场已确认某个黑点为空地时，在实机建图退出后执行：

```bash
bash scripts/start.sh save --offline --confirm-free X Y
```

X、Y为map坐标，单位米，一次确认一个栅格，可重复传入。记录写入map.yaml，只适用于同次建图及对应高度范围。不要据截图批量删除可能的真实障碍；人离开后补扫也可提供清除证据。

## 标定点与地图绑定

点位绑定二维图、坐标原点与三维定位图。重建或修改地图后，校验不符会拒绝旧点位。先将旧stations.yaml改名备份，再在新地图导航会话中重新标定：

```bash
# 在当前地图目录确有旧stations.yaml时执行；map_name不是room_01时替换目录名
mv maps/room_01/stations.yaml maps/room_01/stations.backup_$(date +%Y%m%d_%H%M%S).yaml
bash scripts/start.sh points capture home
bash scripts/start.sh points teach bench_a
```

只复制一份备份、却保留原名stations.yaml，不能解除旧绑定。保存点位不驱动机器人，执行 `points go` 才提交任务；仿真加 `points --simulation`。命令与上层调用见 [操作脚本](../scripts/README.md#标定点命令)。

## PC2地图同步

机载建图在PC2容器内运行，地图实际保存在PC2宿主机绑定的项目目录。先在线save成功，再退出建图，最后复制PCD、二维图、YAML和数据库到自己的电脑。完整命令见 [无线建图与切换地图](../docs/G1_PC2用户使用.md#5-建图和切换地图)。复制点位时同时保留对应地图，不能仅按相同目录名判定地图相同。
