# 开发验证记录

- 改代码时生成的编译日志、回归结果、场景截图、地图重建记录及临时备份统一保存到 `logs/development/`。
- 开发用导航或仿真复测启动时，必须附加 `evaluation_dir:=logs/development`；直接调用评价脚本时使用 `--output-dir logs/development`。
- `logs/evaluation/` 留给用户的日常导航测试。来源不明确的历史记录不要按时间或成功率猜测分类。
- 整理目录时保留原始CSV/HTML，移动后核对内容并更新文档链接；不删除或改写用户的测试结果。
