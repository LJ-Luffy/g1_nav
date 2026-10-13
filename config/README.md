# 配置说明

日常调整从 [hardware.yaml](hardware.yaml) 开始。修改后在项目根目录执行：

```bash
bash scripts/start.sh config
```

| 文件或目录 | 用途 |
|---|---|
| `hardware.yaml` | 网络、雷达外参、机器人轮廓、速度、地图和定位参数 |
| `robot_models.yaml` | G1 模型和关节反馈配置 |
| [camera.yaml](camera.yaml) | PC2 地址、相机 SSH 密钥、图像话题和电脑端 CycloneDDS 设置；独立于建图导航配置 |
| [bt/](bt/README.md) | 单目标点和多目标点导航行为树 |
| [rviz/](rviz/README.md) | 建图、导航显示配置 |
| [generated/](generated/README.md) | 自动生成的运行配置；直接修改会在重新生成时被覆盖 |

常用参数：

| 参数 | 含义 |
|---|---|
| `map_name` | 读写 `maps/<map_name>/` 中的地图 |
| `max_forward_speed`、`max_lateral_speed`、`max_yaw_speed` | 速度上限 |
| `footprint` | 机器人平面轮廓；Nav2 另加 5 cm 余量 |
| `inflation_radius`、`cost_scaling_factor` | 膨胀半径和代价衰减；当前为 0.40 m、10 |
| `navigation` | 到达容差、无进展等待、低速评分和行走朝向偏好 |
| `static_map` | 二维地图导出过滤；部分参数用于纯 PCD 备用投影 |
| `gicp` | 三维地图定位参数 |

默认二维地图为 RTAB-Map 的 5 cm 射线栅格加多帧稳定障碍。`static_map.resolution` 是纯 PCD 备用投影的分辨率。

导航点云按测量时刻的 TF 过滤机器人站立轮廓内回波，并在随机身移动的 `base_link` 中拟合当前地面，避免里程计高度漂移触发地面判定失败。`obstacle_min_height`、`obstacle_max_height` 在导航时表示离该地面的高度；建图沿用原有高度条件。

`/livox/obstacle_marking_points` 只包含高度范围内的障碍点；`/livox/obstacle_points` 保留地面回波用于扫空及点云看门狗。地面拟合需有足够近处点和二维覆盖，允许法向偏离竖直最多 10°、原点地面高度偏差最多 20 cm；不满足时暂停导航点云更新。原始 `/livox/points`、建图输入和地图保持原有流程。站立轮廓之外的摆动肢体回波仍需结合实测检查。

全局代价地图合并静态地图与实时障碍，局部代价地图使用实时障碍；两者共用上述标记和扫空话题。扫空只清除实时层，不覆盖静态墙体。全局路径每秒重规划，让新出现的障碍参与绕行选路。

`navigation.progress_timeout` 默认 6 秒，位置变化超过 10 cm 或朝向变化超过 0.15 rad 都算进展。无进展后刷新两张代价地图的观测，等待 1 秒重新观察，再最多重试一次。

`navigation.minimum_motion_speed` 初始值为 0.12 m/s：离目标超过 50 cm 时，对过小的平移合速度增加代价；设置为 0 可关闭这项低速评分。启用自然行走时，有效朝向调整也算运动，避免压制必要的转身。评分在目标附近停用，保留精细到点。它不强制速度下限；实际可执行的小速度仍需实测。

`navigation.natural_walking: true` 优先向前走，减少无必要的横移和倒退，但保留全向绕障能力。大角度先转身，小角度边走边转；完整转动范围或减速位移可能碰撞时，交给 MPPI 寻找空间。

| 朝向参数 | 当前值与作用 |
|---|---|
| `heading_align_threshold` | 0.70 rad，约 40°；超过后进入转身 |
| `heading_release_threshold` | 0.26 rad，约 15°；转到此范围内继续行走，避免反复切换 |
| `goal_heading_distance` | 0.80 m；开始考虑目标箭头朝向，逐步减轻横移评分 |

设置 `natural_walking: false` 可恢复原来的全向行走偏好。上述参数修改后均需重新生成配置并重启导航。目标附近或避障时仍可能横移、后退；目标箭头与到达方向差别很大时仍需转向调整。

`generated/` 中的六个文件分别供 Livox、FAST-LIO、RTAB-Map、GICP、Nav2 使用，以及记录源配置摘要。它们由生成器重建，不提交到 Git。

部署和运行步骤见 [项目 README](../README.md)。

## 相机配置

[camera.yaml](camera.yaml) 保存 PC2 地址、SSH 密钥、相机工作空间和图像话题。`image_topic` 默认为 `/camera/color/image_raw`，独立启动检查与导航 RViz 共用；修改为实际话题后重启导航即可，无需生成配置。

`color_profile` 为彩色图像的宽、高、帧率，当前是 `848,480,30`；`color_qos: SENSOR_DATA` 配合 Best Effort 订阅，优先显示最新图像。传输仍为原始 ROS 图像话题。修改采集参数后运行 `camera restart`，脚本会同步到 PC2 并检查新分辨率的图像；不需要重新 `camera setup`。

`initial_reset: true` 在启动采集前重置一次 D435i，用于避免这台 PC2 的旧 SDK 在热重启后无帧。服务已经运行时，`camera start` 直接复用，不触发重置。

`ros_domain_id` 应与 `hardware.yaml` 一致，当前为 42。`cyclonedds_uri: null` 表示电脑端清除 `CYCLONEDDS_URI`；需要自定义接收配置时填写 `file:///绝对路径/cyclonedds.xml`。PC2 始终沿用已验证的默认 DDS 配置。

启停命令见 [操作入口](../scripts/README.md)，显示布局见 [RViz 配置](rviz/README.md)。
