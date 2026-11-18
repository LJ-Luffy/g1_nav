# 仿真显示与渲染辅助

由 MuJoCo 仿真入口自动调用，根据本机图形环境设置渲染进程和观察视图。

| 文件 | 作用 |
|---|---|
| [graphics.py](graphics.py) | 为 MuJoCo 观察窗口与 RViz 选择图形环境 |
| [display.py](display.py) | 305走廊外墙的观察显示；雷达和碰撞保留实体墙 |

使用与停止见 [仿真操作](../README.md)，图形选择、帧率和物理/显示分工见 [设计原理](../../../../设计原理.md#仿真模型与资源约束)。开发截图保存在logs/development，仓库展示图放docs/images并注明来源。
