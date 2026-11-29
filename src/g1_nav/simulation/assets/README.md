# 仿真资产与策略清单

固定下载来源、版本、文件校验和外观转换设置，供 MuJoCo 使用。启动时不下载资源，原件和转换结果保存在用户缓存。

| 文件 | 用途 |
|---|---|
| [lab_assets.json](lab_assets.json) | 仪器和机械臂的来源、版本、哈希及坐标转换 |
| [lab_assets.py](lab_assets.py) | 下载、校验并转换外观网格与碰撞代理 |
| [policy_assets.json](policy_assets.json) | MuJoCo依赖、机器人模型和公开步态策略来源 |
| [gr00t_assets.json](gr00t_assets.json) | 工位动作仿真选用的 GR00T Balance/Walk 权重、版本和模型许可 |

在**自己的电脑、项目根目录**执行：

```bash
bash scripts/start.sh simulation assets   # 仪器/机械臂 → ~/.cache/g1_nav/lab_assets/
bash scripts/start.sh simulation setup    # MuJoCo及策略 → ~/.cache/g1_nav/locomotion/
bash scripts/start.sh simulation setup --controller gr00t_decoupled  # 加装工位动作的腿腰控制器
```

命令只准备本地资源，不连接或驱动实机。所需系统依赖、可选模型及许可见 [仿真README](../README.md#依赖与可选模型)，策略与传感器假设见 [设计原理](../../../../设计原理.md#仿真模型与资源约束)。

修改来源或转换规则时维护清单和校验，不直接修改缓存替代版本管理。转换版本不匹配时重新运行simulation assets；碰撞几何变化后重建受影响场景的SLAM地图，见 [建图与保存](../README.md#建图与保存)。
