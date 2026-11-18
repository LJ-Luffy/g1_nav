# 相机服务与图像转发

管理接在PC2宿主机上的D435i，并把最新彩色帧转发给本机RViz；相机数据不参与当前导航定位或避障融合。

| 文件 | 输入 → 输出 |
|---|---|
| [camera_control.py](camera_control.py) | config/camera.yaml → SSH管理的PC2服务和采集参数 |
| [camera_relay.py](camera_relay.py) | PC2原始图像 → 本机 `/g1_camera/image_raw` 及状态 |

在**自己的电脑、项目根目录**执行 `bash scripts/start.sh camera setup` 首次配置，后续使用start、status、logs、restart、stop。PC2需已有Foxy、SDK和驱动；完整操作见 [相机命令](../../../scripts/README.md#相机)，依赖和地址见 [配置说明](../../../config/README.md#相机配置)。

setup生成PC2的相机启动脚本、参数、`g1-camera.service`和管理权限，本机保存专用SSH密钥；工作空间与密钥路径可配置。服务不开机自启，导航结束后仍采集，需camera stop；关闭查看窗口只结束本机显示。

深度、红外、IMU、深度对齐和点云可在camera.yaml按需开启，执行camera restart应用。话题、内参和录制见 [相机数据](../../../docs/G1_PC2用户使用.md#6-相机数据)，传输进程与服务机制见 [设计原理](../../../设计原理.md#6-相机)。
