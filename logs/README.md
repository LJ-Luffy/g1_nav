# 日志与测试数据

保存导航评价、无线会话和开发验证，正式地图在 [maps/](../maps/README.md)。各目录下的README提交Git，运行数据默认不提交。

| 目录 | 保存什么 | 产生方式 |
|---|---|---|
| [evaluation/](evaluation/README.md) | 用户日常实机与 MuJoCo 导航结果 | 普通导航或仿真默认自动记录 |
| [wireless/](wireless/README.md) | PC2和操作电脑的会话、控制台、ROS日志及评价 | wireless start记录，结束后自动取回，fetch可补取 |
| [development/](development/README.md) | 编译、回归、场景截图、地图重建及临时备份 | build/test自动归档；开发导航显式指定evaluation_dir |

每轮打开 `report.html` 看结果。目标数据在 `goals.csv`，过程采样在 `trace.csv` 或无线归档的 `trace.csv.gz`。使用与解读见[评价说明](evaluation/README.md)，统计定义见[设计原理](../设计原理.md#10-评价指标与证据边界)。

整理时保留用户原始CSV和HTML；来源不明的记录不凭日期或成功率猜测分类。移动后核对文件内容并更新链接，开发比较先复制到development。地图更新校验成功后可清理临时旧图和重复大文件，原始扫描、当前地图和测试记录需保留。
