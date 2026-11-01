# ROS工作空间

`src/` 保存源码，`build/` 和 `install/` 为本机构建产物。先完成[主README](../README.md#1-首次部署)中的Humble与系统依赖安装，再按下列顺序安装SDK、编译。命令从 `~/g1_nav` 开始执行。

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
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e ./unitree_sdk2_python
```

这里使用系统Python，避免Conda环境混入ROS。若使用其他安装目录，同步修改hardware的 `cyclonedds_prefix`。版本来源：[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2/tree/v1.3.1)、[宇树SDK安装说明](https://github.com/unitreerobotics/unitree_sdk2_python#installation)。

## 编译

需要Gazebo时，先安装 `ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6-dev`。然后执行：

```bash
cd ~/g1_nav
cp ros2_ws/src/livox_ros_driver2/package_ROS2.xml ros2_ws/src/livox_ros_driver2/package.xml
source /opt/ros/humble/setup.bash
cd ros2_ws
MAKEFLAGS=-j1 colcon --log-base ../logs/development/colcon build \
  --executor sequential --parallel-workers 1 --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ..
bash scripts/start.sh config
```

单任务编译降低内存峰值；编译日志在 `logs/development/colcon/`。之后按[主README](../README.md#2-连接与配置)核对硬件，再启动建图或导航。

只修改本项目导航C++包时可单独重编译：

```bash
cd ~/g1_nav
source scripts/env.sh
cd ros2_ws
MAKEFLAGS=-j1 colcon --log-base ../logs/development/colcon build \
  --packages-select g1_navigation --executor sequential --symlink-install
cd ..
```

编译成功后重新启动程序；在已有终端单独运行ROS命令前，执行 `source scripts/env.sh` 重新加载工作空间。

## 源码与生成目录

| 目录 | 内容 |
|---|---|
| [src/](src/README.md) | 本项目包及雷达、FAST-LIO子模块 |
| `build/` | CMake中间文件，可重新编译生成 |
| `install/` | 节点、插件、模型和ROS环境脚本 |

子模块缺失时在项目根目录执行 `git submodule update --init --recursive`。不要把构建产物当作源码修改或提交。
