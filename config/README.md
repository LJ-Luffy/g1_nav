# 配置目录

保存部署参数、行为树、RViz布局和仿真场景。日常调参从 [hardware.yaml](hardware.yaml) 开始，相机采集从 [camera.yaml](camera.yaml) 开始；固定算法与外参依据见 [设计原理](../设计原理.md#9-参数基线与调参位置)。

## 文件与子目录

| 位置 | 内容 | 修改后如何应用 |
|---|---|---|
| [hardware.yaml](hardware.yaml) | 机内网络、地图、轮廓、速度、容差、规划器、DDS和评价开关 | 执行config，再重启建图或导航 |
| [camera.yaml](camera.yaml) | PC2登录、相机工作空间、采集数据流、接收和显示参数 | 执行camera restart；首次先setup |
| [wireless.yaml](wireless.yaml) | 两端无线IP、PC2项目路径和容器名 | 结束导航后执行wireless configure |
| [robot_models.yaml](robot_models.yaml) | 官方URDF、关节映射和只读反馈校验 | 核对对应型号，重启相关程序 |
| [arms.yaml](arms.yaml) | 仿真与实机共用的手臂增益、重力补偿、速度及交接时长。`waist` 设置腰部保持参数，各演练段设置取放点、间距或高度 | 重启本轮导航，见 [工位动作](../src/g1_nav/arms/README.md#参数与报告) |
| [pc2.Dockerfile](pc2.Dockerfile) | PC2所需Humble容器的安装清单 | 按 [部署指南](../docs/G1_PC2无线导航部署.md)构建环境 |
| [bt/](bt/README.md) | 单目标、多点行为树 | 修改后重启导航 |
| [rviz/](rviz/README.md) | 建图和导航显示布局 | 在RViz重载或重新启动 |
| [scenes/](scenes/README.md) | 三种仿真场景的尺寸、摆放、起点和动态障碍 | 重启仿真；静态几何变化后重建地图 |
| [generated/](generated/README.md) | 节点实际读取的生成参数和无线XML | 查看用途，不直接修改生成参数 |

在**运行导航的电脑、项目根目录**执行：

```bash
cd ~/g1_nav
bash scripts/start.sh config
```

该命令只生成文件，不连接或驱动机器人。修改hardware后重新生成并重启程序；启动会核对生成摘要，直接改generated文件会被拒绝或在下次生成时覆盖。PC2需在容器中运行config，步骤见 [用户指南](../docs/G1_PC2用户使用.md#5-建图和切换地图)。

## hardware常用参数

以下数值指仓库当前hardware配置；完整算法默认值由 [common.py](../src/g1_nav/configuration/common.py)补齐，[generate_config.py](../src/g1_nav/configuration/generate_config.py)负责生成节点参数。

| 参数 | 含义与单位 |
|---|---|
| `network_interface` / `host_ip` / `lidar_ip` | 运行导航的机器连接雷达所用网卡 / 该网卡IPv4 / 雷达IPv4；系统地址需另行设置 |
| `hardware_verified` | 核对网络、安装外参和尺寸后为true；false阻止实机建图、导航启动 |
| `map_name` | 使用或保存 `maps/<map_name>/`，新场地使用新名字 |
| `robot_length` / `robot_width` | 二维规划名义框总长、总宽，当前0.20×0.45 m；不表示任意步态下的完整肢体占用 |
| `collision_guard.padding` | 原始点保护边距，当前每侧6 cm，也用于生成规划与脱困轮廓 |
| `inflation_radius` / `cost_scaling_factor` | 当前0.60 m / 5.0；控制障碍周围绕行代价的范围与衰减，不等于实体尺寸 |
| `obstacle_min_height` / `obstacle_max_height` | 实时避障离地高度，当前8～140 cm |
| `gicp.min_height` / `gicp.max_height` | 定位高度范围，当前12～200 cm，与实时避障独立 |
| `max_forward_speed` / `max_yaw_speed` | 速度上限，当前0.50 m/s / 0.50 rad/s；实际行走会按路线和障碍减速 |
| `navigation.xy_goal_tolerance` / `yaw_goal_tolerance` | 脚下导航中心的位置 / 最终朝向容差，当前5 cm / 0.1 rad；还需连续停稳0.8秒 |
| `navigation.approach_response_time` / `minimum_approach_speed` | 实机末段响应时间和前后行走请求下限，当前 0.35 秒和 0.10 m/s |
| `navigation.minimum_lateral_approach_speed` | 实机末段纯横移请求下限，当前 0.13 m/s。斜走按方向在前后和横移下限之间过渡，迈步效果由里程计反馈 |
| `navigation.blocked_wait_timeout` | 堵路等待秒数；0持续等待，可取消或换目标 |
| `navigation.enable_backtrack_recovery` | 是否允许持续卡住后的受保护短移脱困 |
| `evaluation.enabled` / `sample_rate` | 是否记录 / 采样Hz；采样率支持1～10，不改变控制频率 |

地图分辨率优先采用当前 `map.yaml`，没有地图时使用默认导出设置。位置参考点、轮廓边距、二维导出高度、各处理频率与保护门槛见 [参数基线](../设计原理.md#9-参数基线与调参位置)。到达容差是定位估计下的判断标准，实机绝对精度需独立测量。

## 规划器选择

在hardware的 `navigation` 中选择规划器，并在同一级的smac_2d、navfn、mppi、rpp小节调整对应参数：

| 全局 / 局部组合 | 用途 |
|---|---|
| `smac_2d` + `mppi` | 默认；全向局部控制，允许避障及末段调整时横移、后退 |
| `navfn` + `mppi` | 更换全局路线搜索，保留MPPI局部控制 |
| `smac_2d` + `rpp` 或 `navfn` + `rpp` | 简单路线跟踪对照；原生RPP不产生横移 |

两种全局搜索的行进路段都经过矩形轮廓复核。生成config并重启导航后生效，算法与限制见 [规划与自然行走](../设计原理.md#4-规划与自然行走)。

### 关键参数

只需调整选中规划器对应的小节；未选中的设置不进入当前规划器。以下均位于 `navigation` 内，修改后在运行导航的机器、项目根目录执行 `bash scripts/start.sh config`，再重启导航或仿真。生成配置不驱动机器人。

| 参数入口 | 默认值 | 调整效果 |
|---|---|---|
| `smac_2d.max_planning_time` | 0.20 s | 单次原生搜索的时间预算，增大可留出更多搜索时间 |
| `smac_2d.cost_travel_multiplier` | 2.0 | 越大越偏向低代价区域，可能增加绕行 |
| `navfn.use_astar` | false | false使用Dijkstra，true使用A* |
| `mppi.time_steps` | 35 | 每步0.1 s，默认预测3.5 s；增大看得更远，计算更多 |
| `mppi.batch_size` | 1000 | 每周期候选轨迹数，增大增加采样和计算开销 |
| `mppi.obstacle_weight` | 3.81 | 对应CostCritic，越大越重视障碍代价 |
| `mppi.path_align_weight` | 10.0 | 对应PathAlignCritic，越大越偏向对齐路线 |
| `mppi.path_follow_weight` | 5.0 | 对应PathFollowCritic，越大越重视沿路线前进 |
| `mppi.goal_weight` | 5.0 | 对应GoalCritic，调节接近目标位置的吸引 |
| `mppi.goal_angle_weight` | 3.0 | 对应GoalAngleCritic，调节目标附近朝向评分 |
| `rpp.lookahead_time` | 1.5 s | 按当前速度计算前瞻距离的时间 |
| `rpp.min_lookahead_dist` / `max_lookahead_dist` | 0.30 / 0.90 m | 限定速度自适应前瞻的距离范围 |

数值项需为有限正数；time_steps是至少为2的整数，batch_size是正整数，RPP距离上限不得小于下限，use_astar使用true/false。字段名拼错或值无效会拒绝生成。旧hardware省略这些小节时仍回填相同默认值。

MPPI权重调节轨迹选择，位置和朝向容差仍由原有xy_goal_tolerance、yaw_goal_tolerance控制。预测步长与控制频率保持配套，预测范围、路线裁剪和原生参数映射见 [设计原理](../设计原理.md#规划器参数入口与生成映射)。速度、轮廓、膨胀和保护参数继续使用本页上方的公共入口。

## DDS选择

`dds.navigation` 管建图、导航、RViz及本机图像发布，`dds.camera` 管PC2相机与网络接收。项目默认均为 `cyclonedds`，对应 `rmw_cyclonedds_cpp`；无线和当前隔离仿真要求CycloneDDS。

修改后生成配置、重启进程；相机还需 `camera restart`。宇树SDK使用独立的原生Cyclone DDS库，其路径由 `cyclonedds_prefix` 指定，不能用它代替ROS的RMW插件。通信域与两端边界见 [设计原理](../设计原理.md#11-pc2机载部署与操作端边界)。

## 相机配置

### PC2前置条件

D435i通过USB连接PC2宿主机。PC2需已有Foxy、兼容的RealSense SDK与ROS驱动，并能稳定采集；`camera setup`只配置远程服务，不安装这些依赖。参考 [相机部署](../docs/G1_PC2无线导航部署.md#7-可选相机准备)。

在 **PC2宿主机** 检查：

```bash
source /opt/ros/foxy/setup.bash
source ~/realsense_ws/install/setup.bash
ros2 pkg prefix realsense2_camera
ros2 pkg prefix rmw_cyclonedds_cpp
```

服务默认加载上述环境，并加入 `/opt/ros/noetic/lib/aarch64-linux-gnu` 库路径；其他安装布局需核对 [服务模板](../src/g1_nav/camera/camera_control.py)。启动前先释放占用相机的其他程序。

### 导航电脑设置

| camera.yaml字段 | 应填写什么 |
|---|---|
| `pc2` / `workspace` | PC2可访问的SSH地址 / PC2宿主机相机工作空间绝对路径 |
| `receiver_address` | 自己电脑接收图像所用网卡的IPv4；有线方式填有线IP，无线方式填无线IP |
| `ros_domain_id` / `image_topic` | 与导航相同的ROS域 / 实际采集话题 |
| `color_profile` | 采集宽、高、帧率，当前 `848,480,30` |
| `display_max_fps` / `display_timeout` | 本机转发帧率上限 / 停帧判定秒数 |
| `enable_depth`、`enable_infra1/2`、`enable_gyro/accel` | 按需开启对应数据流 |
| `align_depth` / `enable_pointcloud` | 对齐深度 / 深度点云；均需要先开启depth |

`receiver_address`只需属于实际接收图像的电脑；无线操作电脑的地址可与PC2 hardware中的机内 `host_ip` 不同。修改采集参数后在自己电脑执行 `bash scripts/start.sh camera restart`。启停见 [相机命令](../scripts/README.md#相机)，读取和录制见 [相机数据](../docs/G1_PC2用户使用.md#6-相机数据)。相机数据当前不参与定位或避障融合。

## 无线操作端

在自己的电脑修改wireless.yaml，再执行 `bash scripts/start.sh wireless configure`。该命令生成两端无线XML、更新本机相机地址、重新生成PC2运行配置；旧通信配置备份到两端 `logs/development/wireless_config_<时间>/`。

PC2机内网卡、雷达IP、地图和导航参数仍由PC2的hardware管理。自己的电脑若还需独立运行建图或导航，随后也执行本机config。换Wi-Fi步骤见 [用户指南](../docs/G1_PC2用户使用.md#2-给g1连接wi-fi)。
