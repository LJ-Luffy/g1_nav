# 场景搭建代码

将 [config/scenes](../../../../config/scenes/README.md)的布局和可选资产生成 MuJoCo 使用的场景 SDF 几何，显示、雷达和碰撞使用对应物体的位置尺寸，运行文件写入用户仿真缓存。

| 文件 | 职责 |
|---|---|
| [scene.py](scene.py) | 读取normal、complex和305配置，搭建所选场景 |
| [objects.py](objects.py) | 共用实验台、柜体、仪器、椅子和动态障碍模型 |
| [lab_305.py](lab_305.py) | 按测量数据生成305门窗、柜式实验台和仪器 |
| [world.sdf](world.sdf) | 地板与碰撞几何的基础场景 |
| [moving_obstacles.py](moving_obstacles.py) | 动态障碍移动、转向和近距离让行 |
| [routes.py](routes.py) | 实际场景可通行区域及可重复的随机路线 |

日常修改尺寸、家具摆放、机器人起点和动态障碍时编辑对应YAML，不改缓存。在项目根目录按 [仿真README](../README.md)启动、Ctrl+C结束；修改固定几何后需重建地图，开发复测追加evaluation_dir:=logs/development。

305的wall_furniture支持柜式实验台和连续墙体，已确认的移动机器人不作为固定家具；不把扫描点逐个生成为碰撞块。原始扫描清理与实机地图导出位于 [mapping/import_scan.py](../../mapping/import_scan.py)，测量与补建依据见 [设计原理](../../../../设计原理.md#实测305场景与地图)。
