# ROS工作空间

[src/](src/README.md) 保存雷达驱动、里程计、定位与导航插件和机器人模型。先按 [项目README](../README.md) 安装依赖及SDK，再从项目根目录编译：

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
MAKEFLAGS=-j1 colcon --log-base "$HOME/.cache/g1_nav/colcon" build \
  --executor sequential --parallel-workers 1 --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ..
```

`build/`、`install/` 是本机构建产物；以上命令将编译日志存入 `~/.cache/g1_nav/colcon/`，均不作为源码提交。

运行使用 `bash scripts/start.sh mapping` 或 `bash scripts/start.sh navigation`。单独运行ROS命令时，先执行 `source scripts/env.sh` 加载本工作空间和导航DDS配置。
