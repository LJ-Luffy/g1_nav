# 复杂实验室共享地图

Gazebo与MuJoCo共用。由Gazebo的模拟雷达/IMU经FAST-LIO、RTAB-Map生成，保留同一地图坐标与真值转换；更换物理引擎不另存一份。

```bash
bash scripts/start.sh simulation backend:=gazebo scene:=complex gui:=true
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

map.pcd供定位、map.pgm/map.yaml供导航、map.db供重新导出、simulation.json保存来源与校验。任一后端重新建图保存都会更新这一共享目录，已有标定点需重新核验。
