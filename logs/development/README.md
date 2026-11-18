# 开发验证记录

保存改代码期间的编译日志、离线回归、仿真复测、场景截图、地图重建及临时备份，按时间和任务建立子目录。用户日常测试留在 [evaluation/](../evaluation/README.md)，无线日常会话留在 [wireless/](../wireless/README.md)。

在项目根目录执行，开发导航或仿真复测必须显式指定本目录，例如：

```bash
bash scripts/start.sh simulation backend:=mujoco scene:=normal evaluation_dir:=logs/development
bash scripts/start.sh report logs/development/某次验证目录
```

实机navigation同样追加 `evaluation_dir:=logs/development`；直接调用评价记录器使用 `--output-dir logs/development`。wireless start固定写无线会话目录，开发实机验证在PC2容器直接运行navigation并指定开发目录，见 [部署检查](../../docs/G1_PC2无线导航部署.md#6-检查和交接)。

build日志在 `colcon/`，test结果在 `<时间>_离线回归/`，命令和依赖见 [构建文档](../../docs/build.md)。本目录数据默认不提交Git。比较旧报告时复制原CSV、HTML后再重生成；不改写用户原始结果，不凭成功率或时间推测历史来源。

地图重建完成并校验后，清理临时旧图备份和重复大文件，保留原始扫描、当前地图、测试记录与必要的小型坐标和校验信息。
