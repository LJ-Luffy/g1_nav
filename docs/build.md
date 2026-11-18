# SDK安装与项目编译

`src/` 保存本项目源码，`third_party/` 保存上游依赖；构建产物与源码分开。先完成[主README](../README.md#1-首次部署)中的Humble与系统依赖安装，再按下列顺序安装SDK、编译。以下在**运行完整导航的电脑、项目根目录 `~/g1_nav`**执行；新终端先 `cd ~/g1_nav`。PC2容器环境按 [部署指南](G1_PC2无线导航部署.md)准备，操作电脑只需显示时按 [用户指南](G1_PC2用户使用.md#1-准备自己的电脑首次使用)安装。

## 首次编译前安装 SDK

已有相同版本时可跳过对应部分；首次下载目标目录应不存在。

**1. Livox-SDK2（雷达驱动依赖）：**

```bash
git clone --branch v1.3.1 --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/Livox-SDK2/build --parallel 2
sudo cmake --install ~/Livox-SDK2/build
sudo ldconfig
```

**2. 宇树SDK依赖的原生Cyclone DDS：**

原生库供宇树SDK使用，ROS通信另外依赖主README中的rmw_cyclonedds_cpp插件，两者都需具备。

```bash
git clone --branch 0.10.2 --depth 1 https://github.com/eclipse-cyclonedds/cyclonedds.git ~/cyclonedds
cmake -S ~/cyclonedds -B ~/cyclonedds/build \
  -DCMAKE_INSTALL_PREFIX="$HOME/cyclonedds/install" -DBUILD_EXAMPLES=OFF
cmake --build ~/cyclonedds/build --parallel 2
cmake --install ~/cyclonedds/build
export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd ~/g1_nav
/usr/bin/python3 -m pip install --user --no-binary=cyclonedds 'cyclonedds==0.10.2'
```

**3. 安装宇树Python SDK：** 保持上一步的库环境，在项目根目录执行：

```bash
cd ~/g1_nav
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e ./third_party/unitree_sdk2_python
```

这里使用系统Python，避免Conda环境混入ROS。若使用其他安装目录，同步修改hardware的 `cyclonedds_prefix`。版本来源：[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2/tree/v1.3.1)、[宇树SDK安装说明](https://github.com/unitreerobotics/unitree_sdk2_python#installation)。

宇树SDK使用可编辑安装；移动项目或SDK目录后，重新执行上述 `pip install ... -e ./third_party/unitree_sdk2_python` 命令，更新本机引用路径。更新源码后重新编译，再生成配置。

## 编译

在项目根目录执行，不连接机器人：

```bash
bash scripts/start.sh build
bash scripts/start.sh config
```

仅重编译本项目包：

```bash
bash scripts/start.sh build --packages-select g1_nav g1_navigation g1_description
```

入口使用单任务编译；首次构建准备Livox的ROS2清单，并按 [依赖说明](../third_party/README.md)应用FAST-LIO信号处理补丁。子模块显示该补丁产生的改动属于构建准备的一部分，不要因此丢弃补丁。

构建和安装产物存入 `~/.cache/g1_nav/workspaces/<项目标识>/build`、`install`；不同项目路径使用不同标识，避免工作空间相互覆盖。编译日志存入项目的 `logs/development/colcon/`。目录移动后需要重新编译，不能直接搬用旧CMake缓存。

## 离线检查与开发环境

编译完成后可运行离线检查；本节命令不连接或驱动机器人。

```bash
# 查询当前项目的构建位置
PYTHONPATH=src python3 -m g1_nav.paths workspace
# 运行离线Python检查和C++检查，不启动实机运动
bash scripts/start.sh test
```

新终端运行独立ROS命令前执行 `source scripts/env.sh`。缺少构建产物时会提示先执行build；不会悄悄使用其他项目的安装目录。

离线检查使用ROS域85，仅本机通信；覆盖范围和可选MuJoCo传感器检查见 [tests说明](../src/g1_nav/tests/README.md)。运行仿真复测时另按 [仿真README](../src/g1_nav/simulation/README.md)操作，并指定 `evaluation_dir:=logs/development`。编译和检查可用Ctrl+C中断，修复问题后重跑对应命令。
