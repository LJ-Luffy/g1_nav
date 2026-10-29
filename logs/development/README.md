# 开发验证记录

保存改代码期间产生的编译日志、回归结果、场景截图、故意接触测试、地图重建记录与临时备份。用户日常测试保存在 [evaluation/](../evaluation/README.md)，不放这里。

命令从项目根目录执行。开发导航或仿真复测必须显式指定本目录，例如：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=normal evaluation_dir:=logs/development
# 已有开发复测报告重生成
bash scripts/start.sh report logs/development/某次验证目录
```

实机导航也支持 `evaluation_dir:=logs/development`；直接调用评价脚本用 `--output-dir logs/development`。编译日志路径见[工作空间说明](../../ros2_ws/README.md#编译)。其他检查按日期和任务建子目录保存。

本目录默认不提交Git。整理时保留原始CSV/HTML，不凭时间或成功率猜测历史记录来源；移动记录后核对内容并更新链接。删除这里不会删除maps中的正式地图，但也会失去存于这里的旧图备份。
