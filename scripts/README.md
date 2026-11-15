# 操作脚本

[start.sh](start.sh) 是统一命令入口，[env.sh](env.sh) 为当前终端加载ROS、工作空间和DDS环境。这里只保留命令转发与构建、检查脚本，实现代码位于 [src/g1_nav/](../src/g1_nav/README.md)。以下命令均在项目根目录执行，部署步骤见[主README](../README.md)。

## 建图、导航和报告

| 命令 | 效果 |
|---|---|
| `bash scripts/start.sh build` | 编译项目，日志保存到 `logs/development/colcon/`；不连接机器人 |
| `bash scripts/start.sh test` | 运行离线Python与C++检查，结果保存到 `logs/development/`；不连接机器人 |
| `bash scripts/start.sh config` | 生成运行配置；修改hardware后执行并重启程序 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 启动实机建图，由遥控器带机器人移动 |
| `bash scripts/start.sh save` | 建图运行时保存三维、二维地图 |
| `bash scripts/start.sh save --offline` | 建图退出后，从数据库重导二维地图 |
| `bash scripts/start.sh navigation` | 显示定位与规划，不发实机运动速度 |
| `bash scripts/start.sh navigation enable_motion:=true` | 开启实机导航运动 |
| `bash scripts/start.sh report` | 重生成最近一次日常测试报告 |
| `bash scripts/start.sh report logs/evaluation/某次测试目录` | 重生成指定报告 |

导航可追加 `camera:=false`、`rviz:=false`、`evaluation:=false`。结束按Ctrl+C并等待报告完成。导出高级选项见[地图说明](../maps/README.md)，launch参数见[启动文件说明](../src/g1_nav/bringup/README.md)。

开发复测追加 `evaluation_dir:=logs/development`，直接调用评价脚本使用 `--output-dir logs/development`；不要混入用户测试目录。

离线检查使用本机隔离ROS域85，合成TF和状态不会进入实机导航域。

## 标定点命令

先启动导航；实机移动需 `enable_motion:=true`。仿真在 `points` 后、子命令前加 `--simulation`。

| 命令 | 效果 |
|---|---|
| `bash scripts/start.sh points capture home` | 保存当前停稳的定位位置和朝向，不移动 |
| `bash scripts/start.sh points teach bench_a` | 等待RViz的Mark Station工具选位置、拖朝向，不移动 |
| `bash scripts/start.sh points set bench_a 1.2 2.0 90` | 保存x、y（米）和朝向（度），不移动 |
| `bash scripts/start.sh points list` | 列出当前地图的点 |
| `bash scripts/start.sh points go bench_a` | 导航到实验台，成功后留在那里 |
| `bash scripts/start.sh points go bench_a home --repeat 3` | 实验台→出发点，重复3轮，共6个目标 |
| `bash scripts/start.sh points --simulation go bench_a` | 在当前仿真中前往同名标定点 |

保存类命令覆盖同名点需加 `--replace`。`go` 的 `--pause 5` 表示每点成功后等5秒（默认2秒）；`--timeout 180` 限制单点墙钟耗时，默认0沿用导航等待策略。每点确认成功再发下一点，失败终止序列，Ctrl+C取消该序列自己的目标。

点位在 `maps/<map_name>/stations.yaml`，跟随地图校验。重新建图后需备份并重标，见[地图说明](../maps/README.md#标定点与地图绑定)。

## 上层程序调用

项目负责“到达指定位置并按保存朝向停稳”。上层负责安排先去哪个点、何时执行机械臂或实验操作。例如：

```python
import subprocess

project = "/home/nb2624/g1_nav"  # 改成实际项目路径
subprocess.run(
    ["bash", "scripts/start.sh", "points", "go", "bench_a"],
    cwd=project,
    check=True,
)
# 只有导航成功返回后，才在这里执行后续实验操作。
```

调用前需已启动实机或仿真导航。仿真参数改为 `"points", "--simulation", "go", "bench_a"`。成功返回0、任务失败返回1、中断返回130；参数错误也会非零退出。`check=True` 会在非零退出时抛出异常，上层应处理异常，不继续执行实验动作。

直接接入Nav2 Action时，接口及到达标准见[设计原理](../设计原理.md#8-标定点与显示)。

## 相机

先核对[PC2前置条件](../config/README.md#pc2前置条件)和 [camera.yaml](../config/camera.yaml)，在自己电脑执行：

```bash
bash scripts/start.sh camera setup    # 首次配置SSH密钥及PC2服务
bash scripts/start.sh camera start    # 启动并检查实际图像
bash scripts/start.sh camera status   # 查看状态
bash scripts/start.sh camera logs     # 查看驱动日志
bash scripts/start.sh camera restart  # 同步配置并重启采集
bash scripts/start.sh camera stop     # 停止PC2采集
```

`setup` 不启动相机，按提示在本地终端输入PC2密码即可。导航会自动启动服务；关闭导航或本机终端不会停止PC2采集，PC2下次开机也不会自动采集。

只看相机、不启动导航：

```bash
bash scripts/start.sh camera start
source scripts/env.sh camera
export ROS_LOCALHOST_ONLY=0
rviz2
```

在RViz中添加 **Image**，话题选 `camera.yaml` 的 `image_topic`，Reliability选 **Best Effort**，Durability选 **Volatile**。导航RViz已配置本机转发话题 `/g1_camera/image_raw`。

## 仿真与独立ROS命令

仿真启动、三维窗口、手动建图、仅测试步态、行人操作和固定目标对照统一见[仿真命令说明](../src/g1_nav/simulation/README.md)，与实机共用的标点命令见上文。

```bash
# 当前终端加载导航环境，便于运行ros2 topic等诊断命令
source scripts/env.sh
# 查看统一入口帮助
bash scripts/start.sh --help
```

`source scripts/env.sh camera` 加载相机通信环境。不要用这个环境代替仿真的域84环境去发布仿真目标；仿真目标使用 `points --simulation` 或对应RViz。

## 无线PC2导航

在本机项目根目录执行 `bash scripts/start.sh wireless configure` 更新两端地址；`wireless start` 默认无运动检查，追加 `enable_motion:=true` 后允许实机行走；需要可视化时，另一个本机终端执行 `wireless view` 显示。导航终端Ctrl+C结束并自动取回记录，保存在两端 `logs/wireless/`，中断后用 `wireless fetch` 补取。默认不开相机。前置准备、Wi-Fi/IP和完整步骤见[用户指南](../docs/G1_PC2用户使用.md)。PC2安装清单见[pc2.Dockerfile](../config/pc2.Dockerfile)。

PC2建图运行时，在本机项目目录执行 `bash scripts/start.sh wireless view --mapping` 查看机器人和实时地图；此命令只打开显示，不要求先运行 `wireless start`。标定点使用points capture/set/list/go保存和执行；无线建图、地图同步和SSH启动导航见[用户说明](../docs/G1_PC2用户使用.md)。
