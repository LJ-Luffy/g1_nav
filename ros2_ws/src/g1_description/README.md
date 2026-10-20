# G1 机器人模型

这个 ROS 软件包提供 RViz 使用的宇树官方 G1 模型。

| 内容 | 用途 |
|---|---|
| [urdf/](urdf/README.md) | 机器人连杆、关节和模型结构 |
| [meshes/](meshes/README.md) | 连杆的 STL 几何模型 |
| [UPSTREAM.md](UPSTREAM.md) | 官方来源、版本和 URDF 校验值 |
| [LICENSE](LICENSE) | BSD-3-Clause 许可证 |

URDF 和35个STL文件保留官方几何。建图、导航加载模型与实时关节反馈，用于RViz显示和自身回波过滤；型号及映射在 [config/robot_models.yaml](../../../config/robot_models.yaml) 中配置。

编译方式见 [工作空间说明](../../README.md)。
