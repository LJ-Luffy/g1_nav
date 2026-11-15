# 305 场景共享SLAM地图

由gazebo的传感器经 FAST-LIO、RTAB-Map 和项目地图导出器生成；不是实机地图。

当前图包含修正后的后排实验台和墙壁。地图更新与精度核对方法见[设计原理](../../设计原理.md#7-仿真与评价)。

Gazebo与MuJoCo共用此地图，重新导航：

```bash
bash scripts/start.sh simulation backend:=gazebo scene:=305 gui:=true
bash scripts/start.sh simulation backend:=mujoco scene:=305 gui:=true
```

map.pcd供定位，map.pgm/map.yaml供规划，simulation.json保存校验及真值坐标对应；map.db是本地保留的建图数据库，仅重导出时需要，导航不依赖它。重新建图后请重新标定点位。
