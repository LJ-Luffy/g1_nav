# 配置与调参

日常修改 [hardware.yaml](hardware.yaml)；相机采集修改 [camera.yaml](camera.yaml)。修改硬件参数后执行：

```bash
bash scripts/start.sh config
```

再重启建图或导航。`generated/` 是生成结果，不直接编辑；外参和算法内部默认值在 [common.py](../scripts/internal/common.py)，生成逻辑在 [generate_config.py](../scripts/internal/generate_config.py)。

## 常用设置

| 参数 | 含义 |
|---|---|
| `network_interface`、`host_ip`、`lidar_ip` | 有线网卡、电脑IP、雷达IP；系统网卡地址需另行设置 |
| `map_name` | 读取或保存 `maps/<map_name>/` |
| `robot_length`、`robot_width` | 基础轮廓总长、总宽，单位米，按本机及载物范围核对 |
| `collision_guard.padding` | 最终速度保护在轮廓每侧增加的余量 |
| `inflation_radius` | 障碍周围增加绕行代价的范围，不是整圈都禁止进入 |
| `cost_scaling_factor` | 越大代价越集中，越小影响范围越平缓 |
| `obstacle_min_height`、`obstacle_max_height` | 实时避障使用的离地高度范围 |
| `max_forward_speed`、`max_yaw_speed` | 前进和转向速度上限 |
| `navigation.xy_goal_tolerance`、`yaw_goal_tolerance` | 脚下导航中心的位置及最终朝向容差 |
| `navigation.blocked_wait_timeout` | 堵路等待上限；0为持续等待，可取消或换目标 |
| `navigation.enable_backtrack_recovery` | 是否允许经过安全检查的短距离原路后退 |
| `evaluation.enabled`、`sample_rate` | 记录开关、采样频率，独立于导航控制频率 |

## 规划器选择

在 `hardware.yaml` 的 `navigation` 中设置：

| 组合 | 适用方式 |
|---|---|
| `smac_2d + mppi` | 默认组合；代价感知搜索与全向局部避障，偏好前进，必要时允许横移和后退 |
| `navfn + mppi` | 使用NavFn全局路线，保留MPPI的全向局部避障 |
| `smac_2d + rpp` / `navfn + rpp` | 简单路径跟踪对照；RPP不产生横移，动态绕行能力不同于MPPI |

Smac 2D和NavFn均经过矩形路线复核：普通行进路段放不下机身时，重新搜索绕路。到达仍需满足位置和朝向要求。控制、等待与脱困规则见 [行为树说明](bt/README.md)。

## 默认参数

以下为当前默认值；每次评价报告保存该轮配置，便于比较不同设置。

| 项目 | 数值 |
|---|---|
| 基础轮廓 | 长20×宽45 cm |
| 规划每侧余量 / 外包尺寸 | 7.5 cm / 约35×60 cm |
| 最终速度保护每侧余量 | 6 cm；近障时使用原始点复核 |
| 膨胀半径 / 衰减系数 | 0.40 m / 10 |
| 实时避障 / GICP高度 | 均为12～170 cm，分别配置 |
| 二维地图导出高度 | 8～140 cm，修改后需重新导出地图 |
| 前进 / 后退 / 横移上限 | 0.50 / 0.25 / ±0.25 m/s |
| 转向上限 | ±0.50 rad/s，约±28.6°/s |
| 前后 / 横向 / 转向加速度 | 0.50 / 0.40 m/s² / 0.50 rad/s² |
| 位置 / 朝向容差 | 当前 hardware 为 0.05 m / 0.10 rad，约5.7° |
| 全局重规划 / 局部控制 | 1 / 10 Hz |
| 速度平滑 / 最终出口检查 | 均为20 Hz |
| 局部 / 全局地图更新 | 10 / 3 Hz |
| 局部 / 全局地图发布 | 2 / 1 Hz |
| MPPI候选 / 预测时域 | 600条 / 35步×0.1 s＝3.5 s |
| MPPI采样标准差 vx / vy / wz | 0.12 / 0.10 m/s / 0.16 rad/s |
| MPPI末段减速 | 距目标0.6 m内逐渐收缩；速度上限最低为原上限40%，实际输出由求解器选择 |
| MPPI末段朝向 | 普通接近由MPPI处理；仅目标处当前朝向会碰撞、最终朝向可放下时，安全提前对齐一次 |
| 路线跟随交接 | 距目标0.5 m内交给精调；外围继续跟随绕障路线，避免过早直奔终点切弯 |
| 到达时的运动门槛 | 平移≤0.02 m/s、转向≤0.03 rad/s，连续0.8秒 |
| 进展检查 | 6秒内移动3 cm或转动约2.9°；只用于识别停滞，不代表到达 |
| 路线朝向前瞻 / 辅助转身门槛 | 0.60 m / 约40°进入、15°退出 |
| 朝向辅助的末段边界 | 0.8 m内交接，退出需超过1.1 m；已开始的转向不因越界改变方向 |
| 连续求解失败 / 无进展门槛 | 0.6 / 6 s |
| 堵路重试 / 后退脱困 | 约每2 s重试 / 0.12 m/s后退20 cm一次 |
| 指令 / 点云与里程计 / 定位超时 | 0.35 / 0.40 / 2.5 s |
| GICP地图 / 扫描体素 | 5 / 10 cm；保留薄墙两侧表面，控制扫描点数 |
| GICP初始 / 连续跟踪对应距离 | 1.5 / 0.35 m；已有里程计预测时缩小匹配范围 |
| GICP子图半径 / 最短匹配间隔 | 14 m / 0.8 s |
| GICP点云最大年龄 / 单次修正上限 | 2 s / 2 m、0.7 rad |
| SDK批准结果超时 / 请求有效期 | 0.15 / 0.20 s |

更新频率是计算频率，发布频率是向其他节点发送结果的频率。控制频率与MPPI的模型步长配套；增大显示帧率不会提高控制频率。GICP修正上限是接受匹配的门槛，不是允许的导航误差。

MPPI内部默认值在 `scripts/internal/generate_config.py`；日常只需在hardware修改目标容差和最大速度。末段减速通过Humble原生MPPI的 `setSpeedLimit` 同时约束预测和求解，指令变化评分权重为0.05；没有对求解后的输出额外强制最小速度。依据见 [Nav2 Humble MPPI](https://github.com/ros-navigation/navigation2/tree/humble/nav2_mppi_controller)。以上精度判定基于定位估计，不能承诺实机达到同等绝对精度。

## DDS 选择

`dds.navigation` 控制建图、导航、RViz及本机图像发布，`dds.camera` 控制PC2相机和网络接收端。默认均为 `cyclonedds`，入口也支持 `fastdds`；需安装对应ROS RMW软件包。

修改后重新生成配置、重启相关进程；相机端还需执行 `bash scripts/start.sh camera restart`。宇树高层SDK使用独立的Cyclone DDS原生库，安装位置由 `cyclonedds_prefix` 指定。

## 相机配置

### PC2前置条件

相机通过USB连接PC2。PC2需具备Foxy、与其兼容的RealSense SDK及ROS驱动，并能在相机工作空间中正常采集；安装参考 [宇树深度相机说明](https://support.unitree.com/home/zh/G1_developer/depth_camera_instruction)。项目的 `camera setup` 配置远程服务，不安装或编译这些依赖。

可在PC2检查工作空间，启动驱动后确认本机能收到彩色帧：

```bash
source /opt/ros/foxy/setup.bash
source ~/realsense_ws/install/setup.bash
ros2 pkg prefix realsense2_camera
```

服务模板加载 `/opt/ros/foxy` 和配置的工作空间，并把 `/opt/ros/noetic/lib/aarch64-linux-gnu` 加入SDK库搜索路径；安装布局不同需核对 [服务模板](../scripts/internal/camera_control.py)。原厂取流程序同时占用相机时，需先按官方说明释放设备。

### 导航电脑设置

[camera.yaml](camera.yaml) 中核对 `pc2`、`workspace`、`image_topic`、`receiver_address`；电脑IP及ROS域需与 `hardware.yaml` 一致。使用方法见 [相机命令](../scripts/README.md#相机)。

彩色宽、高、帧率由 `color_profile` 设置，`display_max_fps` 限制本机转发频率，`display_timeout` 是停帧判断时间。修改采集参数后运行 `camera restart`。图像当前仅用于观察，不参与定位或避障。

其他配置：[模型与关节映射](robot_models.yaml) · [RViz](rviz/README.md) · [生成文件](generated/README.md)。
