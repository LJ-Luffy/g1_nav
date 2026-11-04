# 使用补充与文档图片

本目录保存部署说明和文档图片。项目日常入口在[主README](../README.md)，技术设计集中在[设计原理](../设计原理.md)。

| 部署文档 | 什么时候看 |
|---|---|
| [PC2部署说明](G1_PC2无线导航部署.md) | 部署人员：有线配网、环境安装、配置、功能验收和维护 |
| [用户使用说明](G1_PC2用户使用.md) | 操作人员：电脑准备、有线配置G1 Wi-Fi、导航与标定点、建图同步、相机数据和记录 |
| [SDK安装与构建说明](build.md) | 当前外接PC部署和项目编译 |

部署和日常操作分别阅读对应说明。更换Wi-Fi的步骤已包含在用户说明第2节，RViz为可选项。以下图片用于说明场景布局。

| 文件 | 内容与来源 |
|---|---|
| [lab-normal.png](images/lab-normal.png) | 普通实验室全景，项目2026-10-26仿真场景截图 |
| [lab-complex.png](images/lab-complex.png) | 复杂实验室全景，同批场景截图 |

截图用于说明布局，不代表某次导航成绩或最新参数。原始开发截图保留在logs/development；这里仅复制用于文档展示的两张图片，避免链接依赖本机日志或临时目录。化学仪器模型来源及许可见[仿真说明](../src/g1_nav/simulation/README.md#依赖与可选模型)。

截图中的仪器资产来自 [ChemLab-Assets](https://github.com/mbzuai-nlp/ChemLab-Assets)，作者为 Zirui Song、Jiadong Zhang、Jiahao Zhang、Xiaosong Ma、Xiaojun Chang、Xiuying Chen（MBZUAI，2026），采用 [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/)。项目对网格应用节点变换、按颜色合并并布置到自建实验室；资产版本和修改记录见 [lab_assets.json](../src/g1_nav/simulation/assets/lab_assets.json)。
