# 文档入口

按任务选择对应文档，日常完整操作在 [主README](../README.md)，算法与安全机制在 [设计原理](../设计原理.md)。本目录只保存补充指南及仓库展示图片。

| 文档 | 读者与内容 |
|---|---|
| [SDK安装与构建](build.md) | 部署和开发人员：SDK顺序、项目编译、离线检查、缓存和日志 |
| [PC2无线部署](G1_PC2无线导航部署.md) | 部署人员：有线配网、容器安装、PC2配置、检查和交接 |
| [PC2用户使用](G1_PC2用户使用.md) | 操作人员：终端分工、换Wi-Fi、启动导航、点位、建图同步和相机数据 |
| [图片说明](images/README.md) | 文档场景截图、测量图、来源及许可 |

外接电脑方式从主README开始，PC2首次使用先部署再操作。完整命令索引在 [scripts/](../scripts/README.md)，各模块用途在 [src/](../src/README.md)。

截图放在docs/images，帮助理解场景布局和扫描边界，不表示某次测试成绩。开发原图保留在logs/development，文档仅引用仓库内的展示副本。仪器素材来自ChemLab-Assets，版本和转换记录见 [资产清单](../src/g1_nav/simulation/assets/lab_assets.json)，使用范围与许可见 [仿真说明](../src/g1_nav/simulation/README.md#依赖与可选模型)。
