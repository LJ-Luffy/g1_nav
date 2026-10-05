# G1 URDF

[g1_29dof_rev_1_0.urdf](g1_29dof_rev_1_0.urdf) 定义机器人连杆、关节和几何模型引用，使用 [meshes/](../meshes/README.md) 中的 STL 文件。

启动时由 `robot_state_publisher` 发布机器人各连杆的 TF。代码在内存中转换模型资源路径，URDF 文件本身保留官方内容。

模型来源见 [UPSTREAM.md](../UPSTREAM.md)，配置和编译入口见 [模型包说明](../README.md)。
