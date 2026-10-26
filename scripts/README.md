# 操作命令

在项目根目录使用 `bash scripts/start.sh`，入口自动加载ROS和工作空间。首次部署见 [README](../README.md)。

## 建图、导航与评价

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh config` | 根据硬件配置生成运行参数 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 启动建图 |
| `bash scripts/start.sh save` | 建图运行时导出三维和二维地图 |
| `bash scripts/start.sh save --offline` | 从已关闭的数据库重新导出二维图 |
| `bash scripts/start.sh navigation` | 定位、规划和拟发送速度，不输出实机运动 |
| `bash scripts/start.sh navigation enable_motion:=true` | 实机导航 |
| `bash scripts/start.sh report` | 重新生成最近一次评价报告 |
| `bash scripts/start.sh report logs/evaluation/某次测试目录` | 重新生成指定报告 |

导航可追加 `camera:=false`、`rviz:=false` 或 `evaluation:=false`，分别跳过相机启动、关闭RViz或关闭评价记录。退出导航后等待报告生成，数据在 `logs/evaluation/`。

改代码后的开发复测附加 `evaluation_dir:=logs/development`，将报告与日常测试分开；实机导航和仿真入口均支持。编译、单元检查、截图和地图重建等开发材料也保存在 `logs/development/`。

地图导出还支持 `--cloud-only`（仅三维图）、`--from-pcd`（缺少观测证据时的备用投影）。路径与超时参数见 `bash scripts/start.sh save --help`；地图覆盖和数据要求见 [地图说明](../maps/README.md)。

## 地图标定点

先启动导航，再在另一终端操作；仿真在 `points` 后加 `--simulation`。

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh points teach bench_a` | 等待RViz的Mark Station工具拖出位置、朝向，只保存不移动 |
| `bash scripts/start.sh points capture home` | 保存当前停稳后的定位位姿 |
| `bash scripts/start.sh points set bench_a 1.2 2.0 90` | 输入地图x、y（米）和朝向（度） |
| `bash scripts/start.sh points list` | 查看当前地图的标定点 |
| `bash scripts/start.sh points go bench_a home --repeat 3` | 顺序往返3轮，每点成功后停留2秒 |

覆盖同名点需加 `--replace`。`go` 可用 `--pause 5` 改停留时间、`--timeout 180` 限制单点墙钟耗时；默认不限单点时间，沿用导航等待/恢复策略。失败停止序列，Ctrl+C取消自己的活动目标。实机发送运动仍需 `navigation enable_motion:=true`。

上层实验程序通常只需调用 `points go bench_a`：导航到这个点并按保存朝向停稳，成功后机器人留在该点，进程返回0；失败返回1，中断返回130。上层等命令成功返回后才做机械臂等实验操作。`--repeat` 主要用于人工复测，不是日常实验流程的必选项。完整Python调用示例见 [README](../README.md#上层实验程序如何调用)。

保存位置为 `maps/<map_name>/stations.yaml`，修改地图后旧点不可直接复用。标定只检查中心位于已知空地，完整机器人轮廓和当前障碍由导航继续检查。

## 仿真

| 命令 | 作用 |
|---|---|
| `bash scripts/start.sh simulation scene:=normal` | Gazebo普通实验室，120㎡ |
| `bash scripts/start.sh simulation scene:=complex` | Gazebo复杂实验室，384㎡ |
| `bash scripts/start.sh simulation setup` | 安装MuJoCo独立依赖和关节策略 |
| `bash scripts/start.sh simulation backend:=mujoco scene:=normal` | MuJoCo普通实验室导航 |
| `bash scripts/start.sh simulation backend:=mujoco scene:=complex` | MuJoCo复杂实验室导航 |
| `bash scripts/start.sh simulation assets` | 一次性安装3种化学仪器模型，两种后端共用 |
| `bash scripts/start.sh simulation backend:=mujoco scene:=normal task:=mapping` | 使用传感器建图，默认无行人 |
| `bash scripts/start.sh simulation save` | 保存当前仿真建图结果 |
| `bash scripts/start.sh points --simulation go bench_a home --repeat 3` | 在已打开的仿真中按标定点复测 |
| `bash scripts/start.sh simulation backend:=mujoco map_source:=scene test:=basic` | 显式几何先验对照，使用固定坐标模板 |

默认只开RViz，读取本后端、本场景保存的SLAM地图；未建图或地图已过期时会提示先建图。末尾加 `gui:=true` 打开对应三维窗口；切换前先按Ctrl+C退出。仿真建图、保存、手动控制见 [仿真说明](../simulation/README.md)。

MuJoCo三维窗口按F跟随机器人，按O俯瞰场景。自动测试期间不要同时手动发目标；每个目标的原始状态、真值误差和速度仍由原评价系统记录。

## 相机

先完成 [PC2前置条件](../config/README.md#pc2前置条件)，编辑 [camera.yaml](../config/camera.yaml)，再执行：

```bash
bash scripts/start.sh camera setup
bash scripts/start.sh camera start
bash scripts/start.sh camera status
bash scripts/start.sh camera logs
bash scripts/start.sh camera restart
bash scripts/start.sh camera stop
```

`setup` 配置SSH密钥和PC2服务。`start` 检查实际图像，`restart` 同步采集参数并重启。导航会自动启动相机；关闭导航或电脑终端后PC2仍采集，需用 `stop` 停止。服务不开机自启。

独立查看PC2原始图像：

```bash
source scripts/env.sh camera
export ROS_LOCALHOST_ONLY=0
rviz2
```

添加 **Image**，选择 `camera.yaml` 中的 `image_topic`，Reliability设为Best Effort、Durability设为Volatile。导航RViz使用本机转发话题 `/g1_camera/image_raw`。

## 环境与实现

`source scripts/env.sh` 给当前终端加载导航环境，`source scripts/env.sh camera` 加载相机环境。DDS入口在 [hardware.yaml](../config/hardware.yaml)，修改后重启对应进程。

[internal/](internal/README.md) 保存配置生成、地图导出、接口和评价实现；数据关系见 [设计原理](../设计原理.md)。
