# 开发机上的历史数据

这些文件只保存在开发机。克隆仓库即可拿到冻结权重、公开清单、手柄输入和逐场结果。换机从[安装与恢复](../Restore.md)开始。以下命令在 `TrayBot-C/` 运行。

## 2026 年 12 月 28 日　D250 两轮车

本次将 386 个文件路径收进四个包，保留硬链接关系。逐包解到空目录，逐文件核对 SHA-256，再次确认原件未变化后清掉散放的副本。整理前后项目占用约 47.61 → 19.81 GiB，`run/` 约 46.57 → 18.77 GiB。用 `du -sB1` 统计 Linux 文件占用，宿主机磁盘镜像不一定同步缩小。

| 本地包名 | 路径数 | 内容 |
|---|---:|---|
| `v8-base` | 3 | V8 底盘短训、同课程训练与修正版的大断点 |
| `v8-stop` | 8 | 上坡停车微调、长时回报验证的断点和回放池 |
| `v8-tray` | 10 | V8 自由球、实录补训和早期 RL-2 托盘的大断点 |
| `replays` | 365 | 早期驾驶场对照的逐帧回放、模型和遥测 |

四个包合计约 7.03 GiB，位于 `run/archive-d250-20261228/`。手柄输入、正式权重、摘要和评分表仍在原处。查旧实验的 `run/...` 路径时，可按文件名搜索 `"$a"/*.sha256`。若需恢复，先检查[仓库内的清单](d250-20261228.sha256)，再选一个包解到新目录。

~~~bash
set -e
a=run/archive-d250-20261228
cmp docs/archive/d250-20261228.sha256 "$a/SHA256SUMS"
(cd "$a" && sha256sum --quiet -c SHA256SUMS)
name=replays
dest=$(mktemp -d run/inspect-d250-XXXXXXXX)
tar --zstd -xf "$a/$name.tar.zst" -C "$dest"
(cd "$dest" && sha256sum --quiet -c "../archive-d250-20261228/$name.sha256")
~~~

解包后 `$dest` 对应原来的 `run/`，保留其下各次运行的目录结构。恢复训练还需原配置及同次实验的其他文件。复制项目时如需这些原始记录，请另备份整个本地归档目录。V7.6 的去重记录见[上次交接](status/v76-tray.md)。

## V4.1 试驾和 12 月 22 日的本地归档

试驾和回归需要的权重、指令与结果表已随 Git 提交。新机器按[驻车复测](../V41-Idle.md)运行即可。下面两个压缩包仅供开发机查阅原始数据，路径相对于 `TrayBot-C/`。

- `run/drive-20261222.tar.zst` 保存 Xbox 和飞智两次实驾的完整目录。原目录仍有输入、事件、配置和指标。查看完整原局时先解到独立目录，原局包含退出事件。
- `run/experiments-20261222.tar.zst` 保存实验过程中的遥测、重复回放和批量指标。两个包都经逐文件比较和 SHA-256 核对。同名 `.list` 文件列出各自内容。

~~~bash
(cd run && sha256sum -c drive-20261222.sha256 experiments-20261222.sha256)
dest=$(mktemp -d run/inspect-XXXXXXXX)
tar --zstd -xf run/drive-20261222.tar.zst -C "$dest"
~~~

另有 288 份模仿学习开发轨迹已重跑核对，完整状态与决策序列一致。本机 `run/close-Xn4rbz8n/reproduced.tsv` 记录模型、工况路径、半步长标记和摘要，`clips/` 保留首次漂移和越界前后片段。在训练环境里可按数据行号重建单份轨迹，例如第一行。

~~~bash
dest=$(mktemp -d run/trace-XXXXXXXX)
PYTHONPATH=build-rl:rl:tools python run/close-Xn4rbz8n/rebuild.py 1 "$dest/trace.npz"
~~~

## V2.1 诊断与本地归档

在新机器上按[逐轮离地试验](../WheelContact.md#复核命令)重跑即可。正式控制器、路测清单、两组离地诊断的统计摘要和 544 局留出工况的生成程序均随 Git 提交。V2.1 的复测不需要下载 V1、V2 报告包。

开发机还保留了下面的原始数据。它们不随 Git 或 `v2.0.0` 发布。

| 本地路径 | 保留的内容 |
|---|---|
| `run/goal90/contact-study.tar.gz` | 未采纳的补偿方案、复建脚本、3,163 局配对结果、消融和离地事件。复建方法见包内 `frozen-study/README.md` |
| `run/drive-traces.tar.zst` | 16 段手柄实驾的大文件，包括原始回放、遥测及模型。输入、指标与操作事件仍在各自的原目录 |
| `run/impact-traces.tar.zst` | 10 份冲击试验完整轨迹，另含 15 局历史开发试验各自末尾 5,000 行遥测及原有事件表 |
| `run/v22-study.tar.zst` | 原车倾角试验、两种轮端反馈的源码副本、逐场结果和失败片段 |
| `run/hardware-study/`、`run/d250-torque/` | 底盘和扭矩试验的配置、输入、逐场指标与失败片段。可从源码重建的逐帧数据已清理 |
| `run/test-notes.tar.zst` | 早期筛选脚本、统计表和重复验收的记录，用于核对历史开发过程 |

从 `TrayBot-C/` 运行以下命令校验本地归档。查看 `run/*.list` 可定位单个文件，解压到新目录可避免覆盖后续实验。

~~~bash
(cd run && sha256sum -c drive-traces.sha256 impact-traces.sha256 test-notes.sha256 v22-study.sha256)
dest=$(mktemp -d run/study.XXXXXXXX)
tar -xzf run/goal90/contact-study.tar.gz -C "$dest"
(cd "$dest" && sha256sum -c study.sha256)
tar --zstd -xf run/impact-traces.tar.zst -C "$dest"
tar --zstd -xf run/v22-study.tar.zst -C "$dest"
~~~

如需将实驾大文件放回现有的原始目录，先确认 `run/drive-traces.list` 中的文件尚未恢复，再运行 `tar --zstd --keep-old-files -xf run/drive-traces.tar.zst -C run`。历史实驾由当时的不同开发版本生成。核对正式版本时，应使用 Git 中的参考清单。

<a id="v75-local"></a>

## V7.5 的本机原始记录

[换机复测](../V75-Summary.md#从仓库恢复)使用 Git 中的文件。2026 年 12 月 24 日开发机上 12 个 V7.5 临时目录已合并为 `run/archive-v75-20261224/experiments.tar.zst`。归档前占 328.02 MiB，压缩包和校验文件约 130.96 MiB。清理前已将解包内容与原目录逐文件比较，核对 3,250 个普通文件和两个符号链接。其他实验、手柄原始记录和离线基线原样保留。

只在原开发机需要追查日志时执行下面的命令。解包到新目录，`dirs.txt` 列出各阶段原目录名。两个历史 `snapshot/actor.npy` 链接指向当时仓库内的 V7.5.1 第 3,500 批权重，`links.tsv` 记录原目标。

~~~bash
set -e
a=run/archive-v75-20261224
(cd "$a" && sha256sum --quiet -c SHA256SUMS)
d=$(mktemp -d run/inspect75-XXXXXXXX)
tar --zstd -xf "$a/experiments.tar.zst" -C "$d"
(cd "$d" && sha256sum --quiet -c ../archive-v75-20261224/files.sha256)
~~~
