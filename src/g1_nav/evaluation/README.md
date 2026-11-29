# 导航评价源码

独立进程只读监听导航、位姿、速度和可用仿真真值，输出每轮 `goals.csv`、过程采样及一份离线 `report.html`。普通运行的过程文件为 `trace.csv`，新的无线会话在退出时保存为 `trace.csv.gz`。

| 文件 / 目录 | 职责 |
|---|---|
| [navigation_metrics.py](navigation_metrics.py) | 保留公开CLI及原API入口 |
| [recording.py](recording.py) | 状态订阅、目标关联、采样和异步CSV记录 |
| [schema.py](schema.py) | CSV字段、状态名称和输出默认值 |
| [metrics.py](metrics.py) | 到达核验、统计、失败证据及数据读取 |
| [report.py](report.py) | 关键指标、目标表、完整地图上的轨迹图和折叠明细 |
| [templates/](templates/README.md) | 公共页面样式、统计说明及交互脚本 |

导航和仿真默认自动记录，启动终端Ctrl+C后等待报告。手动重生成在**自己的电脑或记录所在机器、项目根目录**执行：

```bash
bash scripts/start.sh report logs/evaluation/某次测试目录
```

将示例路径替换为实际测试目录。重生成从当轮目标 CSV、普通或压缩过程 CSV 及已保存上下文生成 `report.html`。用户解读与人工实测字段见[评价README](../../../logs/evaluation/README.md)，计算口径见[设计原理](../../../设计原理.md#10-评价指标与证据边界)。

日常记录在logs/evaluation，无线会话在logs/wireless；开发复测指定 `evaluation_dir:=logs/development`，直接调用记录入口使用 `--output-dir logs/development`。比较历史报告时先复制到开发目录，保留用户原CSV和HTML。修改字段、统计或模板需同时核对上述使用说明，不以当前参数解释旧测试。

仿真上下文的map_construction保留已保存地图的构建/几何校准来源。几何校准图会在报告说明中明确标记，不将其导航精度解释为纯SLAM建图精度；独立真值转换仍固定，不拟合本轮轨迹。
