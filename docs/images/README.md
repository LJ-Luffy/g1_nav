# 文档图片

供README和305地图说明展示，不参与导航、雷达或碰撞计算。开发原图保存在logs/development，本目录仅保留有助于理解的展示图。

| 图片 | 内容与来源 |
|---|---|
| [lab-normal.png](lab-normal.png)、[lab-complex.png](lab-complex.png) | 项目普通、复杂实验室仿真截图 |
| [305_current_layout.webp](305_current_layout.webp) | 共用305场景的MuJoCo渲染，展示后排实验台与墙体 |
| [305_lab_interior.webp](305_lab_interior.webp)、[305_glass_doors.webp](305_glass_doors.webp) | 按305原始扫描测量重建的室内与玻璃门预览，隐藏天花便于观察 |
| [305_layout_measurements.webp](305_layout_measurements.webp)、[305_portal_measurements.webp](305_portal_measurements.webp) | PCD分层投影与场景测量边界叠加，核对摆放、门窗；布局入口为config/scenes/305.yaml |
| [305_navigation_map.webp](305_navigation_map.webp) | 实机305二维地图预览，包含用户确认空地的清理结果 |

305建筑、工作台和自动化框架由项目建模，缺扫区域为补建，具体设备型号仅作外观参考。仪器来自 [ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)，许可CC BY-NC 4.0；固定姿态UR5e网格来自 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc/universal_robots_ur5e)，模型许可BSD-3-Clause。素材版本、署名与转换见 [资产清单](../../src/g1_nav/simulation/assets/lab_assets.json)及 [设计原理](../../设计原理.md#仿真模型与资源约束)。

截图可能与后续参数、门状态或可选资产不同；几何以对应场景配置和地图校验为准，导航结果以原始测试记录为准。
