# ROS 工作空间

[src/](src/README.md) 保存雷达驱动、里程计、定位节点和机器人模型。`build/`、`install/`、`log/` 由 colcon 编译生成，不提交到 Git。

先按 [项目 README](../README.md) 安装依赖和 SDK，然后从项目根目录编译：

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
MAKEFLAGS=-j1 colcon build --executor sequential --parallel-workers 1 --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O1
cd ..
```

运行使用 `bash scripts/start.sh mapping` 或 `bash scripts/start.sh navigation`，入口会加载编译后的工作空间环境。单独使用 ROS 命令时，在项目根目录执行 `source scripts/env.sh`。
