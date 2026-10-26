# 开发验证记录

这里存放改代码期间的编译/回归检查、自动导航复测、场景截图、故意接触测试，以及地图重建记录和临时备份。日常导航测试报告保存在 [logs/evaluation](../evaluation/README.md)。

开发验证时，在原启动命令后指定本目录：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=normal evaluation_dir:=logs/development
```

实机导航入口也支持 `evaluation_dir`。相对路径按项目根目录计算。普通用户启动命令无需修改，默认仍保存到 `logs/evaluation/`。

重生成某份开发复测报告时显式指定目录：

```bash
bash scripts/start.sh report logs/development/某次验证目录
```

开发数据默认不提交Git。清理本目录不会删除 `maps/` 中的正式地图，但若其中保存了旧图备份，清理后也会失去这份备份。
