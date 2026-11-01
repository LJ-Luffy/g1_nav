# 共用场景

Gazebo与MuJoCo读取同一组布局定义，地图按场景共享，不按后端重复保存。

| 文件 | 用途 |
|---|---|
| [lab_scene.py](lab_scene.py) | 普通、复杂实验室布局与物体几何 |
| [scanned_lab.py](scanned_lab.py) | 305实测布局建模、扫描清理与实机地图导出 |
| [lab.sdf](lab.sdf) | Gazebo基础世界模板 |
| [pedestrian_routes.py](pedestrian_routes.py) | 305动态障碍形状、尺寸、全图可行走区域及随机路线 |
| [pedestrians.py](pedestrians.py) | 动态障碍的移动、转向与近距离让行 |

305测量输入在 [maps/305/layout.yaml](../../../../maps/305/layout.yaml)；共用仪器资源位于 [assets/](../assets/README.md)。场景准备时生成各后端所需文件到 `~/.cache/g1_nav/simulation/`，SLAM地图位于 `maps/simulation_<scene>/`。改变固定布局后需重新建图；不要直接编辑缓存世界。

启动和建图命令见[仿真说明](../README.md)，均在导航电脑的项目根目录执行，不连接实机。
