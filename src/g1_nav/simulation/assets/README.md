# 仿真资产清单

[lab_assets.json](lab_assets.json) 固定仪器模型的来源、版本与校验值，[lab_assets.py](lab_assets.py) 下载、校验并转换网格；[policy_assets.json](policy_assets.json) 固定MuJoCo依赖、机器人模型及步态策略来源。

在导航电脑的项目根目录执行 `bash scripts/start.sh simulation assets` 安装仪器资源，执行 `bash scripts/start.sh simulation setup` 安装MuJoCo与策略。两者只准备本地资源，不连接或驱动实机。下载及转换产物存入 `~/.cache/g1_nav/lab_assets/`、`~/.cache/g1_nav/locomotion/`，不复制到源码目录；启动时不自动下载。

两后端共用仪器资源。来源、许可和可选模型用法见[仿真说明](../README.md#依赖与可选模型)。勿直接修改缓存代替清单；策略输入输出与仿真假设见[设计原理](../../../../设计原理.md#仿真模型与资源约束)。

资源转换版本不匹配时，重新执行 `simulation assets`。仪器坐标转换由清单的 `visual_rpy_deg` 指定；修改碰撞几何后，须按[建图与保存](../README.md#建图与保存)重建受影响场景的仿真地图，不能沿用旧场景签名。
