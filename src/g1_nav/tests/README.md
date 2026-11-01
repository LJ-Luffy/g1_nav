# Python离线检查

覆盖导航保护、定位初始化、模拟雷达、场景几何、动态障碍、真值参考及显示进程监测。测试使用本地数据与模拟对象，不连接或驱动实机。

编译完成后，在导航电脑的项目根目录执行：

```bash
bash scripts/start.sh test
```

该入口同时运行本目录Python检查与 [g1_navigation/test/](../../g1_navigation/test/) 的C++检查，日志保存到 `logs/development/<时间>_离线回归/`。编译入口及依赖见[构建说明](../../../docs/build.md)。仿真运行验证不包含在离线检查中，若另行启动需指定 `evaluation_dir:=logs/development`。
