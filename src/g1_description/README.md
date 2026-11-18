# G1机器人模型包

提供建图、导航中RViz显示和自身回波过滤使用的官方G1模型，不驱动实体关节。

| 内容 | 用途 |
|---|---|
| [urdf/](urdf/README.md) | 连杆、关节和几何引用 |
| [meshes/](meshes/README.md) | 35个官方STL连杆网格 |
| [UPSTREAM.md](UPSTREAM.md) | 官方来源、固定版本和URDF校验值 |
| [LICENSE](LICENSE) | BSD-3-Clause许可 |

输入为模型、`config/robot_models.yaml`及关节反馈，输出为机器人描述、TF和各连杆的自身过滤几何。launch默认使用 `g1_29dof_rev_1_0`，型号与SDK映射见 [robot_models.yaml](../../config/robot_models.yaml)。

在项目根目录执行 `bash scripts/start.sh build --packages-select g1_description` 安装模型；完整工作空间按 [构建说明](../../docs/build.md)。建图或导航入口自动加载，Ctrl+C随启动程序结束。只编译模型不会驱动机器人。

URDF与STL保留官方内容，运行时只改写内存中的资源路径。型号、外参和脚下参考点的关系见 [设计原理](../../设计原理.md#2-定位与坐标系)；不能用修改显示高度代替实际安装校准。
