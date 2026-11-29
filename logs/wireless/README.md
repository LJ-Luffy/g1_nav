# 无线会话记录

网页操作先完成 [无线连接配置](../../docs/G1_PC2用户使用.md)，在 **PC2 宿主机终端**执行：

```bash
docker start g1-nav
docker exec -it -w /home/unitree/g1_nav g1-nav \
  bash scripts/start.sh web --host 192.168.1.20
```

自己的电脑浏览器打开 `http://192.168.1.20:8080`。机器人进入可行走状态后，点「启动导航」，发送目标即可行走。点「结束导航」后，浏览器自动下载本轮导航与手臂报告的 ZIP 到默认下载目录；原始 HTML、CSV 和手臂摘要同时保留在 PC2。可点「下载整轮报告」再次下载。退出网页服务用 PC2 启动终端的 Ctrl+C。[网页步骤](../../docs/G1_PC2用户使用.md#网页导航入口)

终端启动导航、手动打开 RViz 均在**自己的电脑、项目根目录**执行：

```bash
bash scripts/start.sh wireless start enable_motion:=true
# 另一个本机终端查看 RViz
bash scripts/start.sh wireless view
```

在自己的电脑、项目根目录使用 `bash scripts/start.sh wireless start`。在启动终端按 **Ctrl+C**，等待 PC2 结束导航并取回记录。终端分别打印导航和工位动作报告的本机路径。两端使用同一个会话目录名。

```text
logs/wireless/<会话>/
├── computer/
│   ├── session.json            # 连接参数、开始时间和退出状态
│   ├── ssh.log                 # 有连接诊断时保留最近 64 KiB
│   └── rviz/<本次显示>/        # 可选，本机显示诊断
└── pc2/
    ├── diagnostics.tar.gz      # 控制台和 ROS 日志
    └── evaluation/<本轮>/
        ├── report.html
        ├── goals.csv
        └── trace.csv.gz        # 完整过程 CSV 的无损压缩
```

PC2 保留本轮配置、退出状态和归档，操作电脑自动取回。若中途断网，回到本机项目根目录补取最近一轮，或在命令后加会话名。

```bash
bash scripts/start.sh wireless fetch
```

报告内可直接下载对应数据。排查时在文件所在目录用 `gzip -dc trace.csv.gz | less` 查看完整过程，用 `tar -tzf diagnostics.tar.gz` 列出诊断文件。压缩未完成时可读取该轮保存的原始过程 CSV、控制台和 ROS 文件。旧会话沿用其原始目录结构。

`wireless view --mapping` 使用独立的 `mapping_view` 会话。退出显示后，控制台和 ROS 日志也归入一个 `diagnostics.tar.gz`。通过 SSH 手动启动导航时，报告位置由启动命令的 `evaluation_dir` 指定。

建图、相机和记录取回见[用户指南](../../docs/G1_PC2用户使用.md)。报告解读见[评价说明](../evaluation/README.md)。开发复测见[开发记录约定](../development/README.md)。
