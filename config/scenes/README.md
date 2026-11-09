# 三个仿真场景

每个场景的布局独立保存在一个YAML文件中。修改后重启仿真，命令中的scene选择对应文件：

| 文件 | 内容 | 启动参数 |
|---|---|---|
| [normal.yaml](normal.yaml) | 普通实验室，12×10米 | `scene:=normal` |
| [complex.yaml](complex.yaml) | 复杂实验室，24×16米 | `scene:=complex` |
| [305.yaml](305.yaml) | 305实测布局，尺寸依据在measurements | `scene:=305` |

normal/complex中的scene设置尺寸、墙高和机器人起点；objects设置家具、仪器和装饰的位置及大小；partitions设置隔断；stations设置预设测试工位；people设置移动障碍的起点、速度、暂停与路线；test_routes设置基础到达和巡检测试的目标序列。四周外墙按场景宽高生成。

305保留测量字段：scene.room/corridor定义实验室和走廊轮廓；doors/windows定义门窗；benches/wall_furniture/equipment定义实验台、柜体和仪器；people定义移动障碍。frame、cleanup、measurements供扫描坐标处理与测量核对，仿真无需读取原始PCD。

长度单位为米。normal/complex中的yaw、rpy和pose末项为弧度，约1.5708为90°；305中以_deg结尾的字段单位为度。bounds为边界坐标，objects中的sx/sy/sz为物体总尺寸；圆柱size使用半径和长度。

机器人轮廓、速度、避障高度、GICP和地图分辨率统一在[hardware.yaml](../hardware.yaml)。固定布局变动后，已有雷达SLAM地图需重新建图；仅修改移动障碍路线或速度不改变静态地图。

程序按配置生成三维模型、碰撞几何和地图，输出到用户的仿真缓存；原始地图和标定点保存在maps目录。[仿真代码说明](../../src/g1_nav/simulation/README.md) · [设计原理](../../设计原理.md)
