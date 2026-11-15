# 305真实化学实验室

此目录同时保存扫描原件、**实机导航地图**；仿真实测布局在[config/scenes/305.yaml](../../config/scenes/305.yaml)。仿真的传感器SLAM地图在 [../simulation_305/](../simulation_305/README.md)，两者坐标不同，不能互换标定点。

| 文件 | 用途 |
|---|---|
| `305.pcd` | 扫描器原始XYZ/RGB点云，约148 MiB，保持原样，不提交Git |
| `map.pcd` | 清理、校平后的实测三维点，供实机GICP定位 |
| `map.pgm` / `map.yaml` | 实机二维障碍地图，5 cm/格，高度8～140 cm |
| `map_metadata.json` | 原件校验、原始坐标到地图的转换、清理范围及导出校验 |
| [305.yaml](../../config/scenes/305.yaml) | 墙、门、实验台的位置尺寸，以及三处移动机器人和确认空地的清理范围 |

![点云与模型布局测量](../../docs/images/305_layout_measurements.webp)

## 尺寸与外观核对

以下是点云边界测量与估读值，不是独立现场实测值或统计精度保证；坐标不做拉伸。左端门框缺扫较多，其位置估读仍需现场核对。

| 部位 | 当前模型 |
|---|---|
| 实验室前侧 / 中部净长 | 约22.25 / 22.49 m；左墙有轻微倾斜，东墙按可见凹段分段建模 |
| 主体 / 左侧净深 | 约8.15 / 7.28 m，后墙有台阶 |
| 走廊净宽 | 约2.95 m |
| 三扇相同玻璃双开门 | 框外约1.66×2.25 m，净宽约1.56 m；两处完整门框边界约±6 cm，左端缺扫门位约±12 cm |
| 观察窗玻璃开口 | 中/东段约4.10×1.45 m、3.55×1.45 m；左段约2.20×1.45 m，局部缺扫补全；顶部斜角 |
| 左侧两实验台间过道 | 约1.05 m，方向垂直于门所在长墙 |
| 中央 / 右侧台面高度 | 约0.81 / 0.82 m；台下为封闭柜体 |
| 后排西端 | 前方移动机器人已从固定场景及导出定位图中移除，后方实验台约0.82 m高 |
| 后排两段实验台之间 | 墙面约Y=12.19 m，宽约1.15 m；背部及顶部按建筑轮廓延续 |

三扇门位于长墙左端、X约6.11 m及20.03 m处；原X约13.67 m处已封回墙面。门扇均按用户确认向实验室内打开90°，尺寸相同。二维图也按此开启状态保留门洞，不把扫描时的活动玻璃门扇固化成横跨门洞的墙。左端门仅有部分扫描边界，其位置不确定度在上表及layout中单独注明。左侧未扫全的台面按用户说明补全。中央、右侧和沿墙实验台采用连续柜体、柜门及内缩底座；点云可见立面支持封闭结构，门缝和抽屉分格为外观补建。观察窗内侧仪器台及东侧高柜、开放框架设备均已纳入模型。仪器外观按扫描可见边界放置，不能据此认定现场品牌和型号。测量明细与依据保存在 `config/scenes/305.yaml`中的measurements字段。

![三扇门及观察窗立面](../../docs/images/305_portal_measurements.webp)

![305当前固定布局](../../docs/images/305_current_layout.webp)

上图由项目共用SDF生成的MuJoCo场景直接渲染，展示后排实验台与墙体；仪器外观采用ChemLab素材，来源见[设计原理](../../设计原理.md#仿真模型与资源约束)。

## 查看和使用仿真

在本项目根目录执行，每次只开一条，Ctrl+C退出：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true
bash scripts/start.sh simulation backend:=gazebo scene:=305 gui:=true
```

MuJoCo运行真实29关节步态，Gazebo运行底座导航；两者共用家具布局及 `maps/simulation_305/`。MuJoCo按F跟随、O俯瞰；走廊外墙仅观察窗口透明，雷达与碰撞仍保留实体墙。首次换电脑先按[仿真说明](../../src/g1_nav/simulation/README.md)安装引擎、步态和可选仪器资产；无需复制原始PCD即可使用已保存地图。

## 实机305导航

只准备数据不会驱动实机，本次没有修改hardware里的当前地图。部署时：

1. 在 `config/hardware.yaml` 设置 `map_name: "305"`，保留本机网卡、雷达与机器人配置。
2. 执行 `bash scripts/start.sh config`。
3. 先执行 `bash scripts/start.sh navigation` 检查定位与地图；这是默认不发实机速度的模式。用RViz的 **2D Pose Estimate** 设置机器人在305地图上的位置和朝向，核对实时点云与墙体对齐。
4. 确认定位正常后退出，再运行 `bash scripts/start.sh navigation enable_motion:=true` 才执行实机运动，按[标定点步骤](../../README.md#5-保存和使用标定点)保存、执行工位。

例如门前停靠点应先在现场标定成 `entry`，再由上层调用 `bash scripts/start.sh points go entry`；不要把仿真坐标直接当作实机标定点。

本图来自外部扫描器，**不需要map.db即可定位导航**。扫描尺度按米解释；门宽、缺扫区域及关键工作台间距还需现场复核。定位精度需实机测量，不能用点云采样间距代替到达精度。

## 重新处理扫描

退出仿真和实机导航，再在项目根目录执行：

```bash
bash scripts/start.sh simulation scan
```

读取 `305.pcd` 和 [config/scenes/305.yaml](../../config/scenes/305.yaml)，重新写入本目录的 `map.pcd`、`map.pgm`、`map.yaml`、`map_metadata.json`，不修改原件，不修改hardware，不生成碎碰撞块，也不会重建仿真SLAM地图。需要保留现有导出版本时先备份；地图变更后重新标定点位。

三维图删去明确指定的移动物体和空地回波，只保留实测特征。二维图另补完整实验台轮廓；左侧两台缺扫实验台按用户确认补全，中间过道垂直于门所在墙面。未确认的其他回波保留，走廊未观测的地面保留未知。

## 修改仿真布局与重新建图

`config/scenes/305.yaml` 中 `bounds: [xmin, ymin, xmax, ymax]` 单位为米。X沿三扇门的墙，Y从走廊指向后墙；`completed: true` 表示缺扫补建。仪器具体型号、缺扫表面与走廊端部为补建，位置尺寸依据见[设计原理](../../设计原理.md#实测305场景与地图)。

修改家具/墙体后，在项目根目录重新建图；Gazebo或MuJoCo任选一个：

```bash
bash scripts/start.sh simulation backend:=gazebo scene:=305 task:=mapping gui:=true
# 另一终端：例如短时前进；没有自主避障，先观察前方空间
bash scripts/start.sh simulation drive 0.2 0 0 4
# 保持建图运行，机器人停稳后保存
bash scripts/start.sh simulation save
```

完整手动移动步骤见[仿真说明](../../src/g1_nav/simulation/README.md)。保存更新 `maps/simulation_305/`，以后两个后端都使用这一份；不会覆盖本目录的实机地图。
