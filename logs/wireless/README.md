# 无线导航记录

通过 `bash scripts/start.sh wireless start` 启动的每轮导航，以时间和唯一后缀建立目录。

- PC2：`本轮目录/pc2/` 包含控制台、ROS日志、运行配置快照和 `evaluation/` 下的CSV、HTML报告。
- 操作电脑：`本轮目录/computer/` 保存连接参数、控制台和使用 `wireless view` 产生的RViz日志；正常结束后，PC2的 `pc2/` 原样复制到同一轮目录。
- `latest.json` 指向最近一轮。断网后原记录保留，恢复后执行 `bash scripts/start.sh wireless fetch` 补取；较早记录可在后面指定目录名。
- `wireless view --mapping` 的独立显示日志保存在 `mapping_view_<时间>_<后缀>/computer/`，不修改导航会话的 `latest.json`。单独运行 `wireless view` 且没有导航会话时，同样创建独立显示记录。

不会自动录制高带宽相机或原始点云bag。开发复测仍使用 `logs/development/`，日常本机导航仍使用 `logs/evaluation/`。操作步骤见[无线用户指南](../../docs/G1_PC2用户使用.md)。
