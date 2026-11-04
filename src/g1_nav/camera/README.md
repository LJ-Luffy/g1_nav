# 相机管理与转发

[camera_control.py](camera_control.py) 按根目录 `config/camera.yaml` 通过SSH管理PC2服务；[camera_relay.py](camera_relay.py) 独立接收并转发最新图像到本机ROS话题。均不驱动机器人。

在导航电脑的项目根目录执行 `bash scripts/start.sh camera setup` 完成首次配置，后续使用 `start / status / logs / restart / stop`。PC2前置条件及配置见[配置说明](../../../config/README.md#pc2前置条件)，完整命令见[相机操作](../../../scripts/README.md#相机)。

`setup` 生成PC2的 `~/realsense_ws/g1_camera_service.sh`、`g1_camera_params.yaml`、`/etc/systemd/system/g1-camera.service` 和服务管理权限；导航电脑保存专用SSH密钥。工作空间和密钥路径可配置。导航退出不停止PC2相机，下次PC2开机也不自动启动；需执行 `camera stop` 停止采集。

彩色之外，camera.yaml可按需开启深度、深度对齐、点云、左右红外和相机IMU；修改后执行camera restart。话题类型、显示和录制步骤见[相机数据使用](../../../docs/G1_PC2用户使用.md#6-相机数据)。这些开关不改变导航感知链。
