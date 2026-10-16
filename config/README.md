# 配置说明

日常调整从 [hardware.yaml](hardware.yaml) 开始。修改后在项目根目录执行：

```bash
bash scripts/start.sh config
```

| 文件或目录 | 用途 |
|---|---|
| `hardware.yaml` | DDS 类型、网络、雷达外参、机器人轮廓、速度、地图和定位参数 |
| `robot_models.yaml` | G1 模型和关节反馈配置 |
| [camera.yaml](camera.yaml) | PC2 地址、相机 SSH 密钥、图像话题和相机传输参数 |
| [bt/](bt/README.md) | 单目标点和多目标点导航行为树 |
| [rviz/](rviz/README.md) | 建图、导航显示配置 |
| [generated/](generated/README.md) | 自动生成的运行配置；直接修改会在重新生成时被覆盖 |

常用参数：

| 参数 | 含义 |
|---|---|
| `map_name` | 读写 `maps/<map_name>/` 中的地图 |
| `dds.navigation` / `dds.camera` | 统一选择导航与相机使用的 ROS 2 DDS 类型 |
| `evaluation.enabled` / `evaluation.sample_rate` | 导航评价开关 / 轨迹记录频率，默认开启、5 Hz |
| `max_forward_speed`、`max_lateral_speed`、`max_yaw_speed` | 速度上限 |
| `footprint` | 机器人平面轮廓；Nav2 另加 5 cm 余量 |
| `inflation_radius`、`cost_scaling_factor` | 膨胀半径和代价衰减；当前为 0.40 m、10 |
| `navigation` | 到达容差、无进展等待、低速评分和行走朝向偏好 |
| `static_map` | 二维地图导出过滤；部分参数用于纯 PCD 备用投影 |
| `gicp` | 三维地图定位参数 |
| `collision_guard` | 最终速度出口的轮廓余量、停车反应预算和障碍解除确认时间 |

默认二维地图为 RTAB-Map 的 5 cm 射线栅格加多帧稳定障碍。`static_map.resolution` 是纯 PCD 备用投影的分辨率。

导航点云使用硬件外参计算固定的雷达到 `base_link` 变换，过滤站立轮廓内回波并拟合当前地面，不再等待动态里程计 TF。点云保留测量时间，代价地图仍在该时刻进行坐标转换。`obstacle_min_height`、`obstacle_max_height` 在导航时表示离该地面的高度；建图沿用原有高度条件。

`/livox/obstacle_marking_points` 只包含高度范围内的障碍点；`/livox/obstacle_points` 保留地面回波用于扫空及点云看门狗。地面拟合需有足够近处点和二维覆盖，允许法向偏离竖直最多 10°、原点地面高度偏差最多 20 cm；不满足时暂停导航点云更新。原始 `/livox/points`、建图输入和地图保持原有流程。站立轮廓之外的摆动肢体回波仍需结合实测检查。

全局代价地图合并静态地图与实时障碍，局部代价地图使用实时障碍；两者共用上述标记和扫空话题。扫空只清除实时层，不覆盖静态墙体。路径每秒检查两次，目标不变且路径仍有效时继续沿用；失效后重新选路，减少左右切换。

`navigation.progress_timeout` 默认 6 秒，位置变化超过 10 cm 或朝向变化超过 0.15 rad 都算进展。无进展后刷新两张代价地图的观测，等待 1 秒重新观察，再最多重试一次。

`navigation.minimum_motion_speed` 初始值为 0.12 m/s：离目标超过 50 cm 时，对过小的平移合速度增加代价；设置为 0 可关闭这项低速评分。启用自然行走时，有效朝向调整也算运动，避免压制必要的转身。评分在目标附近停用，保留精细到点。它不强制速度下限；实际可执行的小速度仍需实测。

`navigation.natural_walking: true` 优先向前走，减少无必要的横移和倒退，但保留全向绕障能力。大角度先转身，小角度边走边转；完整转动范围或减速位移可能碰撞时，交给 MPPI 寻找空间。

一次转身会保持所选朝向和方向；交回 MPPI 后至少保持 1 秒，减少两种模式反复争夺控制。靠近实际障碍时，会减轻低速与横移代价，让缓慢绕行更容易被选中。

速度桥在平滑器之后，使用测量时刻的里程计对障碍点运动补偿，再检查机器人轮廓的刹停轨迹，必要时降速或停车。`collision_guard.padding` 默认 6 cm，`reaction_time` 默认 0.20 秒，另计点云年龄；`release_time` 默认 0.20 秒。刹停预测依赖配置中的减速度与机器人实际响应，仍需实测核对。

指令超时为 0.35 秒，点云与里程计超时为 0.40 秒，同时检查测量时间是否前进。控制器零速度直接停车，不沿用平滑器的尾段；速度检查回调停滞超过 0.15 秒时，独立 SDK 发送线程改发零速度。每次速度请求的固件有效期为 0.20 秒。

MPPI 短暂求解失败时，按 Nav2 的异常类型返回零速度，并允许最多 0.6 秒等待新路径或观测；持续失败后才进入原有恢复流程。不会沿用上一条非零速度等待。

| 朝向参数 | 当前值与作用 |
|---|---|
| `heading_align_threshold` | 0.70 rad，约 40°；超过后进入转身 |
| `heading_release_threshold` | 0.26 rad，约 15°；转到此范围内继续行走，避免反复切换 |
| `goal_heading_distance` | 0.80 m；开始考虑目标箭头朝向，逐步减轻横移评分 |

设置 `natural_walking: false` 可恢复原来的全向行走偏好。上述参数修改后均需重新生成配置并重启导航。目标附近或避障时仍可能横移、后退；目标箭头与到达方向差别很大时仍需转向调整。

`generated/` 中的六个文件分别供 Livox、FAST-LIO、RTAB-Map、GICP、Nav2 使用，以及记录源配置摘要。它们由生成器重建，不提交到 Git。

部署和运行步骤见 [项目 README](../README.md)。

## DDS 选择

只在 `hardware.yaml` 修改，两个值均可选 `fastdds` 或 `cyclonedds`：

```yaml
dds:
  navigation: fastdds
  camera: cyclonedds
```

`navigation` 控制建图、导航、RViz 和本机图像发布；`camera` 控制 PC2 相机驱动与电脑上的相机网络接收。相机接收继续分进程运行。宇树 SDK 使用原生 CycloneDDS，其 `cyclonedds_prefix`、机器人域编号和网卡设置保持独立。

修改后执行 `bash scripts/start.sh config`，重启建图或导航；修改 `camera` 时还需执行 `bash scripts/start.sh camera restart`，同步 PC2 启动配置。电脑需要所选的导航与相机 DDS 组件，PC2 需要所选的相机 DDS 组件；脚本会在启动前检查缺失项。独立相机命令也读取这里的选择，不要求启动导航。

## 导航评价

`evaluation.enabled: true` 自动启动独立记录进程；`sample_rate: 5.0` 控制轨迹和速度的保存频率，允许 1～10 Hz。数据保存在项目 `logs/evaluation/`。临时关闭可加 `navigation evaluation:=false`，不必修改配置。指标定义与报告使用见 [导航评价](../logs/evaluation/README.md)。

## 相机配置

[camera.yaml](camera.yaml) 保存 PC2 地址、SSH 密钥、相机工作空间和图像话题。`image_topic` 默认为 `/camera/color/image_raw`，独立启动检查与导航 RViz 共用；修改为实际话题后重启导航即可，无需生成配置。

`color_profile` 为彩色图像的宽、高、帧率，当前是 `848,480,30`；`color_qos: SENSOR_DATA` 配合 Best Effort 订阅，优先显示最新图像。传输仍为原始 ROS 图像话题。修改采集参数后运行 `camera restart`，脚本会同步到 PC2 并检查新分辨率的图像；不需要重新 `camera setup`。

`initial_reset: true` 在启动采集前重置一次 D435i，用于避免这台 PC2 的旧 SDK 在热重启后无帧。服务已经运行时，`camera start` 直接复用，不触发重置。

当前 `enable_depth: false` 只采集彩色画面，减少未使用的深度流带来的 USB 负载。其他项目需要深度时可设为 `true`。`display_max_fps` 为本机显示上限；`display_timeout` 为接收停帧判定，默认 0.40 秒，停帧时不反复发布旧图像。

`ros_domain_id` 应与 `hardware.yaml` 一致，当前为 42。选择 CycloneDDS 时，`cyclonedds_uri: null` 使用内置小数据报配置：DDS 消息不超过 1400 B、分片为 1280 B；PC2 启动脚本也使用该配置。自定义接收配置可填写 `file:///绝对路径/cyclonedds.xml`。选择 FastDDS 时不加载 CycloneDDS XML。修改采集端配置后执行 `camera restart` 应用。

CycloneDDS 内置配置通过 `receiver_address` 绑定本机有线地址，应与 `hardware.yaml` 的 `host_ip` 一致；`auto` 恢复自动选择。PC2 地址为 IP 时，发送端也绑定该 IP。导航中的本机图像发布沿用导航的 DDS 和 `ROS_LOCALHOST_ONLY` 设置。

启停命令见 [操作入口](../scripts/README.md)，显示布局见 [RViz 配置](rviz/README.md)。
