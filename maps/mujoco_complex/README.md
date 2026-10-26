# MuJoCo复杂实验室地图

24×16 m（384㎡）场景。通过模拟雷达、IMU、FAST-LIO和RTAB-Map完成14段巡回建图；二维图、三维定位图及数据库校验通过。`simulation.json` 保存独立真值参考，仅供评价使用。

```bash
# 导航与RViz
bash scripts/start.sh simulation backend:=mujoco scene:=complex
# 同时打开MuJoCo三维窗口
bash scripts/start.sh simulation backend:=mujoco scene:=complex gui:=true
```

地图与场景、导出参数绑定，改变场景后需要重新建图。

短程往返检查中，两个目标系统成功；真值位置误差分别为6.25 cm、5.73 cm，朝向误差为3.32°、0.38°。两次位置误差均超出5 cm容差，报告已标出，不能当作精度达标。该检查验证了大图加载及真值评价，不代表全区域导航成功率。

[短程验证报告](../../logs/development/2026-10-26_21-56-18_MuJoCo步态仿真_mujoco_complex/report.html)。
