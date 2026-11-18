# 标定点与任务显示

[stations.py](stations.py)负责地图绑定点位、Nav2顺序任务及RViz标记，输入为当前定位或用户指定的map坐标，输出到 `maps/<map_name>/stations.yaml`。

| 操作 | 前置条件与作用 |
|---|---|
| capture | 导航和有效定位运行；停稳后保存当前站位，不移动 |
| teach | 导航会话和RViz运行；用Mark Station保存位置与朝向，不移动 |
| set / list | 已有对应地图；按坐标保存或查看，不移动 |
| go | 导航已激活；发送目标并等待成功，实机行走需enable_motion:=true |
| serve | launch自动启动；显示点位、当前目标和任务状态 |

在**运行导航的电脑、项目根目录**通过 `bash scripts/start.sh points ...` 使用；仿真在points后、子命令前加 `--simulation`。完整示例、轮次、停留、超时和上层调用见 [命令索引](../../../scripts/README.md#标定点命令)。

点位坐标使用米、保存的朝向使用弧度；set命令输入朝向为度。地图变化后需备份旧点位并重新标定，见 [地图绑定](../../../maps/README.md#标定点与地图绑定)。go失败停止后续序列，Ctrl+C取消本序列自己的目标，执行期间不要由其他客户端发目标。到达与Action关联规则见 [设计原理](../../../设计原理.md#8-标定点与显示)。
