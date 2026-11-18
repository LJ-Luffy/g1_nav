# 配置生成

将用户配置和固定默认值转换为驱动、建图、定位、Nav2实际读取的参数，不启动ROS节点或连接机器人。

| 文件 | 职责 |
|---|---|
| [common.py](common.py) | 默认值、安装外参、几何、配置校验及DDS环境 |
| [generate_config.py](generate_config.py) | 合并模板、生成参数、记录输入和输出摘要 |

输入为根目录 `config/hardware.yaml`、项目默认值、Nav2及上游驱动模板；输出为 `config/generated/` 的JSON、YAML和生成摘要。在**运行导航的电脑、项目根目录**执行：

```bash
bash scripts/start.sh config
```

规划器的关键参数按navigation内的smac_2d、navfn、mppi、rpp分组，校验类型、数值和前瞻上下限后生成；省略时回填默认值。修改hardware后重新生成并重启程序，不直接改生成文件或摘要。字段含义及PC2执行方式见 [配置说明](../../../config/README.md)，参数依据见 [设计原理](../../../设计原理.md#9-参数基线与调参位置)。

无线XML由wireless configure单独生成；env.sh和启动器通过绝对文件URI加载。相机使用自己的图像传输配置，仿真使用隔离域配置，详见 [通信边界](../../../设计原理.md#11-pc2机载部署与操作端边界)。
