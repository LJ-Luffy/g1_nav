# G1机器人模型包

提供建图/导航中RViz显示和自身回波过滤所需的官方模型，不负责驱动实体关节。

| 内容 | 用途 |
|---|---|
| [urdf/](urdf/README.md) | 连杆、关节和几何引用 |
| [meshes/](meshes/README.md) | 35个官方STL连杆网格 |
| [UPSTREAM.md](UPSTREAM.md) | 官方来源、版本和URDF校验值 |
| [LICENSE](LICENSE) | BSD-3-Clause许可证 |

URDF与STL保留官方内容。型号与SDK关节映射在 [robot_models.yaml](../../../config/robot_models.yaml)，启动参数默认 `robot_profile:=g1_29dof_rev_1_0`。

修改或更换模型后按[工作空间说明](../../README.md#编译)编译，再重启程序。型号、雷达安装坐标及自身回波过滤之间的关系见[设计原理](../../../设计原理.md#2-定位与坐标系)。
