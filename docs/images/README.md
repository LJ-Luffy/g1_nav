# 文档图片

- `lab-normal.png`、`lab-complex.png`：项目内普通/复杂实验室仿真截图。
- `305_lab_overview.webp`、`305_lab_interior.webp`、`305_glass_doors.webp`：按用户305.pcd测量重建，由MuJoCo离屏渲染；预览隐藏天花；实体墙不透明，玻璃门窗保留透明材质。建筑、工作台及自动化框架由项目建模；仪器外观来自[ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)，许可CC BY-NC 4.0；固定姿态UR5e网格来自[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc/universal_robots_ur5e)，模型许可BSD-3-Clause。设备品牌型号仅作外观参考，缺扫部分为补建。
- `305_layout_measurements.webp`、`305_portal_measurements.webp`：PCD分层投影与layout.yaml测量边界叠加，用于核对摆放及门窗尺寸。
- `305_navigation_map.webp`：实机305二维地图预览，用户确认的空地区域已清理；三维定位图仅保留实测点。

图片仅用于文档，不参与导航、雷达或碰撞计算。开发原图保存在logs/development，不在此堆放过程记录。
