# G1 机器人模型

这个 ROS 软件包提供 RViz 使用的宇树官方 G1 模型。

| 内容 | 用途 |
|---|---|
| [urdf/](urdf/README.md) | 机器人连杆、关节和模型结构 |
| [meshes/](meshes/README.md) | 连杆的 STL 几何模型 |
| [UPSTREAM.md](UPSTREAM.md) | 官方来源、版本和 URDF 校验值 |
| [LICENSE](LICENSE) | BSD-3-Clause 许可证 |

URDF 和 35 个 STL 文件按官方模型保留。建图、导航默认加载此模型，关节反馈只用于显示；模型选择和反馈参数在 [config/robot_models.yaml](../../../config/robot_models.yaml) 中配置。

编译方式见 [工作空间说明](../../README.md)。
