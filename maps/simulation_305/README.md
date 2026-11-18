# 305实验室MuJoCo 仿真地图

当前为传感器采集基础上的场景几何校准图，供 MuJoCo 使用。原始数据库保留，固定真值转换未重新拟合；几何校准用于减少建图偏差对导航验收的影响，不用于评价纯SLAM精度。具体三维/二维重建方法和校验值记录在simulation.json。

本目录与 [实机305地图](../305/README.md)坐标不同，不能交换地图或标定点。

map.pcd供定位，map.pgm/map.yaml供规划，map.db保留原始建图记录，simulation.json保存场景校验与可用真值参考；stations.yaml按需保存点位。文件含义及保留规则见 [地图README](../README.md)。

在**自己的电脑、项目根目录**完成依赖和编译后，任选一条启动：

```bash
bash scripts/start.sh simulation scene:=305 gui:=true
```

只驱动本机仿真，启动终端Ctrl+C结束并等待报告。缺图或静态布局变化时按 [建图与保存](../../src/g1_nav/simulation/README.md#建图与保存)重建；保存会更新本目录。地图变化后重新标定点位。模型与精度边界见 [设计原理](../../设计原理.md#7-仿真与评价)。
