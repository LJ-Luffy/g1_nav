# G1 URDF

[g1_29dof_rev_1_0.urdf](g1_29dof_rev_1_0.urdf)定义29DOF机器人的连杆、关节、几何及 [网格](../meshes/README.md)引用，由建图和导航launch加载，不单独执行。

输入为官方模型，输出为robot_description和关节坐标链。型号与SDK关节映射在 [robot_models.yaml](../../../config/robot_models.yaml)，安装外参依据见 [设计原理](../../../设计原理.md#雷达安装外参的来源)。不通过只改显示模型代替实测安装校准。

保留官方文件及校验值，来源见 [UPSTREAM.md](../UPSTREAM.md)，编译和使用见 [模型包README](../README.md)。
