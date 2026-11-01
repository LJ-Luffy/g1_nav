# 报告模板片段

[report_head.html](report_head.html) 保存页面开头及公共样式，[report_method.html](report_method.html) 保存统计口径说明，[report_script.html](report_script.html) 保存报告内交互脚本。

由上级 [report.py](../report.py) 读取并与当前测试的图表、表格拼装为单个 `report.html`，无需网络资源。仅修改片段不会自动更新已有报告；开发验证先复制测试数据到 `logs/development/` 再生成。模板中统计说明必须与[评价口径](../../../../设计原理.md#10-评价指标与证据边界)保持一致。
