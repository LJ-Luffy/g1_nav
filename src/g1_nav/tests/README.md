# Python离线检查

本目录使用本地数据、模拟对象及隔离ROS夹具检查关键接口，不连接或驱动实机。C++回归位于 [g1_navigation/test](../../g1_navigation/test/)，由同一测试入口调用。

| 覆盖范围 | 检查重点 |
|---|---|
| 规划器配置 | 新旧配置兼容、参数进入活动插件、预测范围与路线裁剪、非法输入不覆盖生成文件 |
| 运动保护与控制衔接 | 时效、刹停、近障减速、靠台起步、末段站位与转向连接、已有重叠退出及SDK停车后的恢复 |
| 定位与坐标 | 初始位姿、关节雷达外参、速度滤波、地图原点变化 |
| 地图导出 | 逐批点云加权、多帧观测及地图生成 |
| 仿真传感器 | 雷达采样、逐点时间、IMU与腰部传感器安装 |
| 场景与评价参考 | 家具几何、动态障碍、固定真值坐标参考及地图校准来源 |
| 显示和无线 | 图形选择、渲染合并、进程收尾、无线记录与配置 |
| 网页导航 | 会话启停、点位读写、初始定位、配置保存、预览统计和报告关联 |

## 运行与结果

完成 [依赖与编译](../../../docs/build.md)后，在**自己的电脑、项目根目录**执行：

```bash
bash scripts/start.sh test
```

入口使用本机ROS域85，结果保存到 `logs/development/<时间>_离线回归/python.log` 和cpp.log。Ctrl+C可中断，修复后重跑。不包含完整仿真行走验收；另行复测按 [仿真README](../simulation/README.md)指定 `evaluation_dir:=logs/development`。

## 可选MuJoCo传感器检查

test_mujoco_sensors.py编译腰部关节链，核对雷达和内部IMU随关节的运动及自定义安装标定。系统Python未安装MuJoCo时会跳过；完成simulation setup后，在项目根目录补充运行：

```bash
source scripts/env.sh
~/.cache/g1_nav/locomotion/venv/bin/python3 -m unittest \
  src/g1_nav/tests/test_mujoco_sensors.py -v \
  > logs/development/mujoco_sensor_tests.log 2>&1
```

## 验证范围

简化运动响应可检查末段控制、刹停和连续停稳的一致性，不能代替真实关节步态或实机验证。实体占用需按同一时刻的姿态、三维几何与接触核对，不用不同时刻肢体投影合并出的矩形代替。

测试算法依据、参数和精度边界见 [设计原理](../../../设计原理.md)。仅整理文档时核对命令入口、链接和图片即可，不为文档更新启动实机或重型仿真。
