# 导航评价

运行原来的导航命令即可自动记录。结束测试时，在导航终端按 **Ctrl+C**，等待“导航评价报告”路径出现，再双击对应的 `report.html`。图表可离线查看。

```text
logs/evaluation/测试时间_测试模式/
├── report.html  # 成绩表、地图轨迹、速度曲线、异常时间线和负载
├── goals.csv    # 每个已接受目标一行，含位置/朝向误差、耗时、停顿和行走方式
└── trace.csv    # 默认每秒 5 次的位置、速度和状态记录
```

报告明确区分 `hardware` 实机、`dry_run` 拟发送速度和 `simulation` 离线模拟。模拟结果不能作为实机精度。

修改 [hardware.yaml](../../config/hardware.yaml) 的 `evaluation.enabled` 可关闭记录，`sample_rate` 允许 1～10 Hz。修改后重新生成配置。临时对照测试可用：

```bash
bash scripts/start.sh navigation evaluation:=false
```

重新生成最近一次报告，或指定某次测试目录：

```bash
bash scripts/start.sh report
bash scripts/start.sh report logs/evaluation/某次测试目录
```

测试结束后，可用表格软件补填 `goals.csv` 中的 `manual_position_error_cm`、`manual_yaw_error_deg`、`manual_collision_count`、`manual_takeover_count` 和 `manual_note`，再重新生成报告。自动统计不会把未人工确认的碰撞次数写成零。

统计口径：

- 位置、朝向误差使用新鲜定位和 TF；优先取站稳后的 0.8 秒平均值。若下一目标已开始，则使用完成时刻的快照并标注。它是定位估计误差，真实精度需卷尺等独立测量。
- RViz 的 **2D Goal Pose** 通过 `/goal_pose` 提供目标坐标。直接调用 Action 的客户端若没有发布该话题，仍记录结果、耗时和过程，目标误差留空；不把规划路径终点冒充原始目标。多点任务作为一个 Action 记录，未捕获原始目标时同样留空。
- 取消、换目标、中断、中途加入的任务单独标记，不计入“成功/已完成”分母。定位缺失时显示空白，避免误报零误差。
- Nav2 有时将被新目标替换的旧任务标为终止。只有同时观察到新任务和明确的抢占记录时才标为“换目标”，并保留原始 Action 状态码供核对。
- 停顿指开始运动后，平移小于 0.02 m/s、转向小于 0.03 rad/s 持续至少 1 秒；排除已知目标 30 cm 内的调整。路程由连续里程计计算，重规划按规划 Action UUID 计数。
- 相机统计来自原有接收进程，没有再次订阅完整图像。统计的是接纳/发布帧率及本机收帧间隔，不能当作 RViz 渲染帧率或端到端视频延迟。
- `cloud_hz` 是导航过滤后点云的有效更新频率，不是雷达原始发包频率。`fitness_m2`、`inlier_ratio` 用于观察 GICP 匹配质量，不能换算成真实定位精度。

记录进程仅订阅数据，以较低 CPU 优先级运行；CSV 写入有界队列，写入落后会丢弃过程采样并在报告中标注。单轮过程 CSV 达到 100 MiB 后停止增加过程数据，目标结果继续保存。图表在记录结束后生成。报告生成受限时，CSV 仍可用于重新生成。
