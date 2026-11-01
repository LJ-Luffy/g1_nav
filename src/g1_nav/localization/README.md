# 里程计适配

[odom_adapter.py](odom_adapter.py) 将雷达里程计转换为导航使用的里程计和坐标关系；由实机与仿真的launch启动，不单独配置一套定位参数。

FAST-LIO上游源码位于 [third_party/ros/](../../../third_party/README.md)，本项目GICP实现位于 [g1_navigation/](../../g1_navigation/README.md)。输入话题、TF关系及雷达安装外参见[设计原理](../../../设计原理.md#2-定位与坐标系)，日常定位与初始位姿操作见[主README](../../../README.md#4-实机导航)。本模块不发送运动指令。
