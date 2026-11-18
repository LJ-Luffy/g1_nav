# 上游依赖

本目录保存固定版本的上游子模块。项目自己的实现位于 [src/](../src/README.md)，日常操作见[主README](../README.md)。

| 目录 | 用途 |
|---|---|
| `ros/FAST_LIO_ROS2/` | 雷达与IMU融合里程计 |
| `ros/livox_ros_driver2/` | Livox雷达点云、IMU驱动 |
| `unitree_sdk2_python/` | 宇树运动接口、关节反馈使用的Python SDK |

这些依赖分别提供雷达点云/IMU、融合里程计和宇树通信接口，由本项目的launch及速度/关节桥调用；不从此目录直接运行上游示例。

首次克隆使用 `git clone --recurse-submodules`；已有源码在项目根目录执行 `git submodule update --init --recursive`。SDK安装与编译见[构建说明](../docs/build.md)。子模块的README和许可由上游维护，不在此修改；更新依赖版本应另做兼容性验证。

只有 `ros/` 参与colcon源码发现，Python SDK单独安装，避免将所有上游示例加入构建。

[patches/fast_lio_ros2_signal_handler.patch](patches/fast_lio_ros2_signal_handler.patch) 移除FAST-LIO中覆盖ROS 2默认信号处理的代码，由构建入口自动应用。ROS 2在专用线程处理退出，避免直接在POSIX信号回调中调用shutdown。补丁随本项目保存，上游README和许可保持原样。
