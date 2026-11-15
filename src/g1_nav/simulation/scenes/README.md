# 场景搭建代码

布局入口是[config/scenes](../../../../config/scenes/README.md)，日常修改家具位置、场景尺寸、机器人起点和移动障碍时编辑对应YAML。

| 文件 | 用途 |
|---|---|
| [scene.py](scene.py) | 读取normal、complex、305配置，搭建所选场景 |
| [objects.py](objects.py) | 共用的实验台、柜体、仪器、椅子和移动障碍模型 |
| [lab_305.py](lab_305.py) | 按测量数据生成305玻璃门窗、柜式实验台与仪器 |
| [world.sdf](world.sdf) | 地面、光照和物理插件的基础世界 |
| [moving_obstacles.py](moving_obstacles.py) | 动态障碍的移动、转向和近距离让行 |
| [routes.py](routes.py) | 全图可行走区域和可重复的随机路线 |

输入为布局YAML和可选[仪器素材](../assets/README.md)，输出为共用场景几何；显示、雷达、碰撞和地图使用同一份几何。运行文件保存在用户缓存。原始扫描处理和实测地图导出位于[mapping/import_scan.py](../../mapping/import_scan.py)。

305的 `wall_furniture` 支持柜式实验台和连续墙体；后排西端移动机器人不生成固定模型。墙面使用单个盒体，柜体沿用模块化碰撞体，不将扫描点逐个变成碰撞几何。尺寸与扫描依据见 [设计原理](../../../../设计原理.md#实测305场景与地图)。

[启动与停止](../README.md) · [设计原理](../../../../设计原理.md)
