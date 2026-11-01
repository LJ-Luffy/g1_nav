# 标定点与任务显示

[stations.py](stations.py) 保存地图绑定点位、顺序执行Nav2目标，并显示当前任务与剩余路线。

输入为当前定位或用户指定的地图坐标，点位保存到 `maps/<map_name>/stations.yaml`。`capture / teach / set / list` 不驱动机器人；`go` 才发送目标。重新建图后需备份并重新标定，不能复用失效的坐标。

在导航电脑的项目根目录操作，完整保存、执行和上层程序调用示例见[标定点命令](../../../scripts/README.md#标定点命令)。实机执行前须已启动允许运动的导航；仿真用 `points --simulation`。Ctrl+C取消本命令自己的目标；失败停止当前序列。
