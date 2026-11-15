# 配置生成

[common.py](common.py) 管理固定默认值、外参、配置校验与DDS环境；[generate_config.py](generate_config.py) 生成节点参数并记录输入摘要，用于启动时检查配置是否过期。

输入为根目录 `config/hardware.yaml`、机器人型号及上游参数模板；输出到 `config/generated/`。在导航电脑的项目根目录执行：

```bash
bash scripts/start.sh config
```

只生成文件，不连接或驱动机器人。修改配置后需重启相应程序；不要直接修改生成文件。用户可调项及含义见[配置说明](../../../config/README.md)，参数依据见[设计原理](../../../设计原理.md#9-参数基线与调参位置)。

建图、导航、RViz和相机统一使用CycloneDDS。`scripts/env.sh` 和建图/导航启动器通过 `CYCLONEDDS_URI` 加载 `config/generated/cyclonedds_wireless.xml` 的绝对文件URI，从其他工作目录启动也能使用同一无线配置。XML由 `wireless configure` 生成；相机保留自己的传输配置，仿真保留本机隔离配置，见[无线操作说明](../../../docs/G1_PC2用户使用.md)。
