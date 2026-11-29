# 操作脚本

本目录提供统一入口，不保存导航算法。命令由 [start.sh](start.sh) 转发到 [Python模块](../src/g1_nav/README.md)，[env.sh](env.sh) 加载当前项目的 ROS、工作空间和 DDS 环境。

**以下命令在运行导航的电脑、项目根目录执行。** 外接电脑直接执行；PC2 使用 [容器操作步骤](../docs/G1_PC2用户使用.md)。自己的电脑上的 `wireless` 和 `camera` 命令另见下文。首次安装按 [主README](../README.md#1-首次部署)，本页用作命令索引。

```bash
cd ~/g1_nav
bash scripts/start.sh --help
```

## 建图、导航和报告

| 命令 | 前置条件与效果 | 保存位置 / 停止方式 |
|---|---|---|
| `bash scripts/start.sh build` | SDK已安装；编译项目，不连接机器人 | 产物在用户缓存；日志在 `logs/development/colcon/` |
| `bash scripts/start.sh test` | 已编译；运行离线 Python 与 C++ 检查，不连接机器人 | 结果在 `logs/development/<时间>_离线回归/` |
| `bash scripts/start.sh web --simulation` | 本机 MuJoCo 网页，浏览器启动仿真并导航 | 默认 8080 端口；终端 Ctrl+C 退出网页服务 |
| `bash scripts/start.sh web --host 192.168.1.20` | PC2 容器内启动网页，IP 换成当前 Wi-Fi 地址；使用见[网页说明](../src/g1_nav/web/README.md) | 本轮报告由导航入口保存；页面按钮结束导航 |
| `bash scripts/start.sh config` | 已填写 `hardware.yaml`；生成参数，不驱动机器人 | `config/generated/`；生成后退出 |
| `bash scripts/start.sh mapping sigterm_timeout:=60` | 网络和配置就绪；采集雷达建图，机器人由遥控器控制 | `maps/<map_name>/map.db`；先save成功，再Ctrl+C |
| `bash scripts/start.sh save` | 建图仍运行、机器人停稳；导出三维和二维地图 | `maps/<map_name>/`；成功后退出 |
| `bash scripts/start.sh save --offline` | 建图已退出、有数据库；只重导二维图 | 同上；不修改PCD和数据库 |
| `bash scripts/start.sh navigation` | 已有地图；检查定位、规划和保护，不发送实机速度 | 默认记录评价；Ctrl+C结束 |
| `bash scripts/start.sh navigation enable_motion:=true` | 定位正常、机器人已进入可行走状态；允许实机行走 | 默认 `logs/evaluation/`；Ctrl+C并等待报告 |
| `bash scripts/start.sh report` | 已有日常测试；重生成最近一次报告 | 更新该轮 `report.html`，保留CSV |
| `bash scripts/start.sh report logs/evaluation/某次测试目录` | 重生成指定测试报告，也支持开发或无线报告路径 | 同上 |
| `bash scripts/start.sh report --output-dir logs/development` | 重生成最近一次开发复测报告 | 更新开发目录中对应的 `report.html` |

同一时间只运行一套实机建图或导航。地图导出选项见 [地图说明](../maps/README.md#保存与重新导出)，完整编译说明见 [build.md](../docs/build.md)。离线检查使用本机隔离 ROS 域85，仿真使用域84。

### 导航常用参数

| 参数 | 默认值 | 效果 |
|---|---|---|
| `enable_motion` | `false` | `true` 才调用实机速度接口 |
| `rviz` | `true` | `false` 不打开显示，也不请求自动启动PC2相机服务 |
| `camera` | `true` | 与RViz同时开启时请求启动PC2相机服务；`false` 跳过此请求 |
| `evaluation` | `auto` | 跟随hardware；`true/false` 临时覆盖记录开关 |
| `evaluation_dir` | `logs/evaluation` | 相对项目根目录，也支持绝对路径 |

相机采集一旦启动，退出导航后仍运行，需单独 `camera stop`。模型与关节反馈等诊断选项见 [启动编排](../src/g1_nav/bringup/README.md#常用参数)。

开发导航或仿真复测必须追加 `evaluation_dir:=logs/development`；直接调用评价记录器使用 `--output-dir logs/development`。历史报告的开发比较先复制到开发目录，保留用户原始CSV和HTML。

## 标定点命令

`capture/teach/go` 需要对应地图的导航会话和有效定位；`set/list` 可直接读写地图点位。保存类命令不驱动机器人，`go` 发送 Nav2 目标。实机行走需主导航已启用 `enable_motion:=true`。

| 命令 | 效果 |
|---|---|
| `bash scripts/start.sh points capture home` | 连续停稳后，保存当前脚下导航中心的位置和朝向 |
| `bash scripts/start.sh points teach bench_a` | 等待RViz的Mark Station工具指定位置和朝向 |
| `bash scripts/start.sh points set bench_a 1.2 2.0 90` | 按x、y（米）、朝向（度）保存 |
| `bash scripts/start.sh points list` | 列出当前地图的点 |
| `bash scripts/start.sh points go bench_a` | 前往实验台，成功后留在那里 |
| `bash scripts/start.sh points go bench_a home --repeat 3` | 实验台→出发点，重复3轮，共6个目标 |
| `bash scripts/start.sh points --simulation go bench_a` | 在当前仿真中执行；其他子命令也在points后加 `--simulation` |

保存同名点需加 `--replace`。点位保存在 `maps/<map_name>/stations.yaml`，地图变化后需备份旧文件并重新标定，见 [地图绑定](../maps/README.md#标定点与地图绑定)。

`go` 每点成功后再发下一个，失败停止；Ctrl+C取消本序列自己的目标。执行期间不要另用RViz或其他客户端发目标。

| `go`选项 | 默认值 | 含义 |
|---|---|---|
| `--repeat 3` | 1 | 将给定点名序列重复3轮 |
| `--pause 5` | 2秒 | 每点成功后的停留时间 |
| `--timeout 180` | 0 | 单点墙钟时限；0沿用导航等待策略 |

## 工位动作

导航空闲且机器人停稳后，在**运行导航的电脑、项目根目录**执行。PC2 在容器内执行。本机仿真在 `run`、`status` 或 `stop` 前加 `--simulation`。

```bash
bash scripts/start.sh arm-demo run tube_transfer  # 模拟取放试管并收臂
```

动作也可选 `single_reach`、`dual_reach`、`wrist_sweep`、`dual_grasp`、`hand_over`、`pipette`。`status` 查看状态，`stop` 收臂结束动作，导航继续运行。[工位动作说明](../src/g1_nav/arms/README.md)

## 上层程序调用

上层安排站点顺序和仪器操作，本项目负责到达指定站位并按保存朝向停稳。调用前保持导航运行：

```python
from pathlib import Path
import subprocess

project = Path.home() / 'g1_nav'  # 改为实际项目目录
subprocess.run(
    ['bash', 'scripts/start.sh', 'points', 'go', 'bench_a'],
    cwd=project,
    check=True,
)
# 只有成功返回后，才在这里执行机械臂或实验操作。
```

仿真参数改为 `['bash', 'scripts/start.sh', 'points', '--simulation', 'go', 'bench_a']`。成功返回0、任务失败返回1、中断返回130，参数错误也会非零退出。上层应处理异常，确认目标结果后再继续操作。直接接入 Nav2 Action 的接口和到达标准见 [设计原理](../设计原理.md#8-标定点与显示)。

## 相机

在**自己的电脑、项目根目录**执行。PC2宿主机需已安装Foxy、RealSense SDK及驱动，配置见 [相机前置条件](../config/README.md#pc2前置条件)。

```bash
bash scripts/start.sh camera setup    # 首次配置SSH密钥及PC2服务，按提示输入密码
bash scripts/start.sh camera start    # 启动并检查实际图像
bash scripts/start.sh camera status
bash scripts/start.sh camera logs
bash scripts/start.sh camera restart  # 修改camera.yaml后同步并重启采集
bash scripts/start.sh camera stop
```

`setup` 不启动采集；服务不开机自启。关闭导航或本机终端不会停止PC2采集。

单独查看原始画面：

```bash
bash scripts/start.sh camera start
source scripts/env.sh camera
rviz2
```

添加 **Image**，话题选 `camera.yaml` 的 `image_topic`，Reliability选 **Best Effort**、Durability选 **Volatile**。导航RViz使用本机转发话题 `/g1_camera/image_raw`。深度、红外、内参、点云、IMU及录制见 [相机数据](../docs/G1_PC2用户使用.md#6-相机数据)。

## 仿真与独立ROS命令

[仿真README](../src/g1_nav/simulation/README.md)集中提供安装、场景导航、手动建图、步态测试、移动障碍及固定目标对照；点位命令复用上文。开发运行仍需指定开发记录目录。

```bash
# 为独立ros2 topic等诊断命令加载实机导航环境
source scripts/env.sh navigation
# 接收相机原始话题时使用相机通信环境
source scripts/env.sh camera
```

这些环境设置只影响当前终端和子进程。仿真目标使用 `points --simulation` 或对应RViz，不能沿用实机通信域发仿真目标。

## 无线PC2导航

以下在**自己的电脑、项目根目录**执行；PC2先按 [部署指南](../docs/G1_PC2无线导航部署.md)准备容器、SDK和地图。

| 命令 | 用途与停止方式 |
|---|---|
| `bash scripts/start.sh wireless configure` | 按 `config/wireless.yaml` 更新两端DDS配置和本机相机地址；先结束导航 |
| `bash scripts/start.sh wireless start` | SSH启动PC2导航，默认无运动；终端保持运行，Ctrl+C结束并取回记录 |
| `bash scripts/start.sh wireless start enable_motion:=true` | 允许PC2收到目标后驱动实机行走 |
| `bash scripts/start.sh wireless view` | 本机查看导航；Ctrl+C只关闭显示，PC2导航继续运行 |
| `bash scripts/start.sh wireless view --mapping` | 查看已经运行的PC2建图，无需先运行wireless start |
| `bash scripts/start.sh wireless view --camera` | 查看导航并接收相机画面；先按上节启动相机 |
| `bash scripts/start.sh wireless fetch` | 补取最近会话记录；后面可指定较早的会话目录名 |

无线入口默认关闭相机和PC2端RViz，固定在两端 `logs/wireless/` 保存会话。结束后自动取回并打印本机报告路径，过程采样和诊断日志采用无损压缩。文件说明见[无线会话记录](../logs/wireless/README.md)。开发复测在PC2容器直接运行导航并使用 `evaluation_dir:=logs/development`，见[部署检查](../docs/G1_PC2无线导航部署.md#6-检查和交接)。换Wi-Fi、点位命令、SSH建图和地图同步见[用户指南](../docs/G1_PC2用户使用.md)。
