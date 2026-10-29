# Gazebo复杂实验室地图

本目录保存24×16 m（384㎡）场景的传感器SLAM地图：`map.pcd` 用于GICP定位，`map.pgm` 与 `map.yaml` 用于导航；本机 `map.db` 保存建图记录，`simulation.json` 保存场景校验及可用的真值坐标参考。不是实机地图。

从项目根目录启动，对应三维窗口与RViz都会打开：

```bash
bash scripts/start.sh simulation backend:=gazebo scene:=complex gui:=true
```

只看RViz时去掉 `gui:=true`。场景或静态建图参数变化后需重新建图：

```bash
bash scripts/start.sh simulation backend:=gazebo scene:=complex task:=mapping gui:=true
# 另一终端，完成覆盖并停稳后保存：
bash scripts/start.sh simulation save
```

保存成功后退出建图再导航。完整手动覆盖步骤见[仿真说明](../../simulation/README.md#建图与保存)，地图文件及标定点约束见[地图目录](../README.md)。
