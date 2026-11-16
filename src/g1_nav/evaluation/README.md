# 导航评价

评价进程只读监听导航状态，不参与规划或运动控制。输入为导航、定位、速度及可用的仿真真值，输出为每次测试目录中的CSV与可独立打开的HTML报告。

| 文件 / 目录 | 职责 |
|---|---|
| [navigation_metrics.py](navigation_metrics.py) | 保留原有调用接口及命令入口 |
| [recording.py](recording.py) | 订阅、采样、目标关联、CSV记录与结束时生成报告 |
| [schema.py](schema.py) | CSV字段、状态名称与默认输出位置 |
| [metrics.py](metrics.py) | 到达核验、统计计算、失败证据与数据读取 |
| [report.py](report.py) | 图表绘制、表格及报告拼装 |
| [templates/](templates/README.md) | 报告公共HTML、样式与交互脚本 |

导航结束时自动出报告。手动重生成用 `bash scripts/start.sh report <测试目录>`，在导航电脑的项目根目录执行；读取CSV后更新该目录的 `report.html`，不改写CSV。报告解读与人工实测字段见[评价说明](../../../logs/evaluation/README.md)，统计口径见[设计原理](../../../设计原理.md#10-评价指标与证据边界)。

日常测试写入 `logs/evaluation/`；开发复测必须指定 `evaluation_dir:=logs/development`，直接调用记录入口时使用 `--output-dir logs/development`。对历史报告做开发比较时先复制到开发目录，保留原始CSV与HTML。

速度保护的触发点和近点使用脚下水平坐标，JSON状态中的 `geometry_frame` 和CSV的 `guard_geometry_frame` 明确该约定；点距是相对导航中心的距离，不等于外壳净间隙。普通过程CSV只保存有界摘要，不能单独确认每个回波的物理来源；逐点来源核验由开发维护时采集原始数据完成。旧记录缺少坐标系标记时结合当时实现解释，不改写原数据。

排查短暂停车时，可对照过程CSV的 `gate_compute_ms`、`gate_tick_gap_ms` 与 `sdk_approval_timeout_stops`，分别查看准入计算耗时、周期开始间隔及授权过期停车。两项时间均为墙钟毫秒，采样口径见[设计原理](../../../设计原理.md)。

轨迹图保持统一蓝线，各任务分段绘制，往返路线会重叠。目标坐标缺失时用空心圆和编号标出实际结束位置，不据此补算到达误差。RViz目标请求按记录端接收时刻关联任务，目标消息的发送端时间不用于跨电脑时序配对。
