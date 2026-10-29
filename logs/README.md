# 日志与测试数据

| 目录 | 放什么 | 如何产生 |
|---|---|---|
| [evaluation/](evaluation/README.md) | 用户日常实机、Gazebo、MuJoCo导航测试 | 普通导航/仿真默认自动记录 |
| [development/](development/README.md) | 改代码时的编译、回归、截图、地图重建与临时备份 | 开发复测指定 `evaluation_dir:=logs/development` |

报告可直接打开 `report.html`，每点与过程原始数据分别在 `goals.csv`、`trace.csv`。文件默认不提交Git。

来源不明确的历史记录不凭时间、成功率重新分类；整理时保留原始CSV/HTML，移动后核对内容及文档链接。这里不存正式地图，正式地图在 [maps/](../maps/README.md)。
