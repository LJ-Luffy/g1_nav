# 报告模板片段

`report.py` 将这些片段与当轮目标表、完整地图轨迹图合成一份离线 `report.html`。[报告生成源码](../report.py)

| 文件 | 用途 |
|---|---|
| [report_head.html](report_head.html) | 页面开头和公共样式 |
| [report_method.html](report_method.html) | 页脚的统计提示 |
| [report_script.html](report_script.html) | 目标表筛选及末列明细的展开与收起 |

修改片段后，已有报告不会自动更新。先将测试数据复制到logs/development，再在项目根目录执行 `bash scripts/start.sh report <复制后的目录>` 验证，不覆盖用户原报告。说明需与 [评价口径](../../../../设计原理.md#10-评价指标与证据边界)和 [报告使用说明](../../../../logs/evaluation/README.md)保持一致；接口和字段见 [评价源码](../README.md)。
