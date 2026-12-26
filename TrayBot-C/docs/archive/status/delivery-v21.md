# 换机复验与 V2.1 冲击恢复

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## 2026-12-20 07:17 CST　交付复验

V1、V2 平地 M0～M5 和本轮扩展路测的可执行项已完成。两版各 567/567 项常规与交叉验证通过。从证据包的六份逐局表重新配对，原来通过的 4,184 局全部保留，新增 152 局通过。启用冲击恢复的 5,238 局中通过 4,336 局，V1 为 2,174/2,619，V2 为 2,162/2,619。统计含刻意重复的诊断项。失败的 902 局包括 98 局车身触地、221 局碰框、197 局倾角提前终止、386 局跑到结束但至少一项门槛未满足。所有失败均保留。复核见 `run/course/lab/audit-shipment.py` 与 `run/course/logs/audit-shipment.log`。

- 首次在新目录生成首页时，链接检查误把稍后生成的 `recovery/report.html` 当成缺失文件。首错见 `run/course/logs/overview-first-failure.log`。只修改了 `tools/overview.py`，已知报告目标检查其 Markdown 来源，其他链接仍要求目标存在。使用 `/usr/bin/python3 tools/overview.py` 生成 23 个报告页与 1 个球距查询页。从两压缩包中排除这 24 个网页，在 `run/course/blank-render` 重建并逐个核对，内容完全一致。前后源码清单仅此脚本的散列变化。无动力学、采样、增益、评分与试验配置变更。
- `bash tools/archive.sh TrayBot-C/run/course/prepack2.zip`、`python3 run/course/delivery/distribution.py run/course/prepack2.zip`、`TB_COMPILE_JOBS=5 bash run/course/delivery/portable.sh distribution2 run/course/prepack2.zip` 在新目录完成。只复用依赖下载档。离线预检、接口自测、十种组合与 780 mm 校核均通过。无窗口 64/64、图形 65/65，空环境无窗口运行和原生回放与已测的 V2 坡道轨迹一致。见 `run/course/logs/distribution2*.log`。`run/validated/recovery/frozen.sha256` 覆盖包内除本交接记录外的 121 个文件，含外层项目约定。
- 独立用 ffprobe 检查并用 ffmpeg 完整解码六段 H.264 实录，全部为 30 FPS。双版对照与恢复前后为 1080p，分别 72 秒和 31.5 秒。两段原界面路线各 16 秒，往返 30 秒、连续驾驶 120 秒，均为 1440 × 900。见 `run/course/logs/check-clips.log`。离线浏览器从单独解压的 `打开报告.html` 正常跳转、打开视频与球距页。`python run/course/delivery/browser.py run/course/evidence-only/TrayBot-C/run run/course/browser-final` 通过桌面、手机、4 个分章播放器与 6 组交互曲线检查，见 `run/course/logs/browser-final.log`。
- `python3 tools/evidence.py ../TrayBot-V1-V2-Final-Evidence.zip` 写入 11,999 项。解压到 `run/course/distribution2` 后，在其 `TrayBot-C` 中执行三份清单的 `sha256sum -c --quiet`，再执行 `python3 tools/evidence.py --verify-samples run/rechecked` 与 `python3 tools/evidence.py --verify-drives run/driving-rechecked`。36 局路测共 529,755 步，含原判失败 9 局，8 局驾驶共 456,000 步，全部逐帧复现。两份 `matches.json` 与包内原件逐字节一致。见 `run/course/logs/copy-recheck.log`。整套路测逐步复验见前文。精简包提供每局指标，完整原始轨迹保留在实验机。
- 在该独立构建里运行 `./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/packaged-demo`。默认 830 mm、固定立柱质量、种子 0、1.2 m/s、8° 上下坡与 10 mm 连续颠簸通过。球距 RMS 4.886 mm，峰值 26.311 mm。RTX 5080、D3D12、私有 Mesa 25.2.8，60.044 FPS，最低滑动秒 59 FPS，最长帧间隔 20.33 ms，实时率 0.999996。`replay.bin` 与独立无窗口结果逐字节一致。见 `run/course/distribution2/TrayBot-C/run/packaged-demo/{graphics,metrics}.json`。
- 2,568 份早期调试轨迹无损压缩，逐份核对解压内容与校验值，节省 20,273,289,421 字节。清单在 `run/course/diagnostics-compression.csv`。含新解压复验目录，`du -sh run` 约 405 GiB。只读 `results/` 与原始基线散列一致。
- 结论限于本机仿真。建议从 V2、1.2 m/s 开始。急剧单轮撞击需要降低速度，3 m/s 左轮撞 10 mm 陡边凸台时两版均碰框。两版合计 120 局标称道路中有 72 局球盘接触峰值超过原 2 N 选型假设，实物定型前还需校核接触模型与结构承载。按用户安排暂缓实体手柄。未测实体车、真实锁屏、关显示器和主机休眠。时钟注入、窗口帧率和内存结果见前文。
- 交付源码 `../TrayBot-V1-V2-Roads.zip` 和证据 `../TrayBot-V1-V2-Final-Evidence.zip`。外层目录执行 `sha256sum -c TrayBot-V1-V2.sha256` 校验，打开 `打开报告.html` 查看。下一条复现命令可用 `./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8`。需要复查样本时可用 `python3 tools/evidence.py --verify-samples run/verify-road-copy`，输出使用未占用目录。

## 2026-12-20 10:02 CST　GitHub 归档、换机复验与磁盘清理

在外层 `TrayBot/` 初始化 Git，使用 `gh repo create chubbyk-uu/TrayBot --private --source=. --remote=origin` 建立私有仓库。`main` 是开发分支。原始输入、V1 平地版、V2 平地版分别在 `archive/rev-c`、`archive/v1-flat`、`archive/v2-flat`，全新克隆后按文件核对 32、82、92 项，内容一致。`v2.0.0` 为两版道路验收快照，122 个源码文件与交付包逐字节一致。Release 的源码、证据、校验清单回下载后通过 `sha256sum -c TrayBot-V1-V2.sha256`。原始输入 `TrayBot-RevC.zip` 在本机保留。

**复原验证。** 本轮使用同一 WSL2 主机上的独立克隆和隔离环境。没有第二台物理主机。未改控制器、仿真、基线或评分规则。

- `gh repo clone chubbyk-uu/TrayBot` 后在新目录执行 `bash restore.sh --gui --reports`。从上游重新下载并校验 MuJoCo、ImGui、ImPlot。禁用继承的 ROS、Python、图形及 SDK 环境变量，系统包已存在，apt 安装列表用模拟模式核对。原生无窗口 64/64、图形 65/65。无窗口程序动态链接清单不含图形库及 Python。
- 以 Python 3.12 新建 venv 并安装 `requirements-analysis.txt`。首次检查继承了宿主机的 ROS 模块路径。清除 `PYTHONPATH` 后依赖检查通过。机械测试 6/6、十组与 780 mm 校核、辅助脚本 24/24 通过。证据包共 11,999 个文件，离线重复恢复新写入 0 项。重建的 23 个报告页和球距查询页与归档相同。单独恢复的报告通过桌面和手机浏览器测试，仓库 15 份 Markdown 的 156 个本地链接在恢复后均有效。
- 在独立克隆的 `TrayBot-C/` 中执行 `python3 tools/reproduce.py verify all --jobs 16 --ram --out run/verification`。按 `reference/road-cases.tsv` 逐局重建模型与轨迹，验证模型和回放字节的 SHA-256、物理步数、结束原因、判定、球距 RMS 及峰值。10,476/10,476 一致，181,108,108 步，耗时 21 分 38 秒。包括原控制 1,054 次失败与恢复控制 902 次失败。`matches.tsv` 为 1,309,750 字节，SHA-256 为 `0fefb0e02829921208178da86ddf3aaff5bd53918620ebf9b2854e0e9aa7f654`，与索引中对应列再次比对相同。每局临时文件随复验结束释放。
- 用 `/usr/bin/python3 tools/wsl_mesa.py --root <新目录> --jobs 6` 从 Launchpad 恢复 Ubuntu 25.2.8 的源码与锁定依赖，应用 D3D12 补丁并在独立前缀构建。`TRAYBOT_MESA_PREFIX=<新目录>/install ./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/isolated-gpu` 使用新构建的 Gallium，RTX 5080 平均 60.045 FPS，最低滑动秒 59，实时率 0.999995，种子 0、830 mm、固定立柱质量，球距峰值 26.311 mm。回放与无窗口结果一致。保留原有共享私有 Mesa，不改系统 GL。

**磁盘结果。** 使用 `du -x -B1` 按已用块统计，硬链接不重复计数。外层工程由 405.70 GiB 降至约 1.05 GiB，减少约 404.65 GiB。清理前 `run/` 占 404.19 GiB，其中 `run/terrain/` 占 330.03 GiB。按文件类型另计，遥测 145.39 GiB、二进制回放 119.10 GiB、早期调参归档 107.26 GiB。

- 从 GitHub 回下载的证据包恢复约 950 MiB 报告、指标和复验样本。逐文件比对后替换本地实验输出。清理 31 个旧构建、8 项缓存、5 个本地交付副本、早期调参及重复轨迹。共享内存的 14 份中断复验临时文件已对照原模型和轨迹前段，另释放约 256 MiB。明细在本机外层 `logs/storage-20261220.tsv`。保留 `build`、`build-ui`、运行依赖、原始资料、只读基线和全部工况复原索引。
- 清理后重新构建并运行两套 CTest，仍为 64/64 和 65/65。`python3 tools/reproduce.py audit` 通过。`tools/evidence.py --verify-samples` 与 `--verify-drives` 再次逐帧匹配 36 局路测和 8 局驾驶，包括 9 局原失败。当前目录的原生 GUI 同一路线平均 60.044 FPS，最低 59，实时率 0.999996。
- WSL 文件系统内的空闲空间已恢复。Windows E 盘的动态 VHDX 仍约 626.73 GiB，宿主卷剩余约 46.02 GiB。压缩将中止目标发行版，本轮未主动关闭用户会话。离线压缩方法见 `docs/Restore.md`。
- 下一条小规模复现命令为 `python3 tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/my-route`。输出已存在时取新名字。

## 2026-12-20 手柄转向与加速档

手动驾驶专项。默认 `standard` 保持原参数。`drive --drive-profile sport` 读取 `traybot.json` 的 `sport_drive`，键盘和 SDL 共用。仿真倍率仍为 1。控制器在行进和制动时收小转向目标，按车体质量和惯量计算加速度余量，补偿转弯时托盘支点的向心、科里奥利和角加速度项。V2 同步更新预测模型。原有电机、接触、传感、失败条件和自动工况不变。

证据在本地 `run/pad-speed-GStrZUNJ/`。以下文件名相对该目录。真实原档记录为 `run/xbox-check-u4R34U88/drive/`，830 mm、固定质量、种子 0、V2。左摇杆已到顶，实测峰值 0.611 rad/s。原记录 30 秒时仍在运动。用无窗口程序对旧记录重新积分，30,000 帧无差异，见 `legacy.json`。

- `sweep/summary.csv` 中只提高速度和转向参数的 fast 组在相同摇杆操作下球偏移峰值 172.53 mm，max 组碰框。保留失败回放。加上速度相关的限转和支点补偿后，630 mm 组斜向急换向仍超出 10° 估算条件，见 `formal/summary.csv`。只收纵向加速度时等线密度 630 mm V1 仍达 10.85°，见 `final/summary.csv`。按纵向余量的平方收小横向加速度目标，保留原地转速。
- `confirmed/summary.csv` 为最终 300 组加速档和 12 组原档对照。通过原生 runCase 重算，积分 1 ms，无窗口同步求解。对比用原记录的死区后输入按新旧上限缩放，原时刻不变，追加 4 秒回中。V2 830 mm 原档与加速档的球 RMS 分别为 6.34、7.74 mm，峰值 25.39、29.74 mm，路程 10.07、14.65 m。独立阶跃测试从给指令计时，满杆原地一圈 10.893、3.411 秒，到各自 90% 转速耗时 0.634、0.442 秒。稳态直行 1.2、1.9 m/s。两轴同时满指令时测得稳态偏航约 0.60、1.00 rad/s。
- 加速档包括两控制器、两立柱模式、630/730/780/830/930/1030 mm 六个高度各六种操作，另有固定质量 630/830/1030 mm 种子 0～19、等线密度 630 mm 种子 0～9 随机换向。固定质量 830 mm 两控制器另测 4° 上下坡以及 10 mm 起伏、凸台、槽、坑、粗糙和混合路，16 组都覆盖目标路面。确定性组种子 0。所有加速档工况正常到时，无倒地、碰框、落球和丢记录。各组球 RMS 最大 19.26 mm、峰值最大 66.85 mm，最大倾角 9.86°，最后 1 秒绝对速度及偏航角速度最大 0.0332 m/s、0.0115 rad/s。对照值依次为 30 mm、100 mm、10° 和停车 0.05 m/s。自由驾驶单列，不能据此推断自动轨迹跟踪通过。
- 加速档超出原力矩估算的 1 rad/s 车体角速度等假设。实测四路最大力矩 4.00、4.00、1.125、1.195 N·m，轮电机在个别工况触及连续上限，单路最长累计饱和 0.106 秒出现在 V2 凸台。原摇杆记录重算未发生饱和。详见各组 JSON 的 over_budget_s、min_reserve_Nm 和 cost.saturation_s。
- 实体 Xbox 通过 WSL XInput 和 SDL2 接入。加速档新开 60 秒窗口的 3,603 次采样均为零，`xbox-sport/` 只证明静止运行。另用本地 `virtual-test.py` 创建进程内 SDL 虚拟手柄，将原档操作反算为摇杆轴量后按单调时钟送入，运行 `virtual-pad drive --controller mpc --input gamepad --drive-profile sport --duration-s 35`。V2 真实时间窗口行驶 14.63 m，球 RMS 7.63 mm、峰值 30.93 mm，末秒平均绝对速度 0.00159 m/s、偏航 0.00083 rad/s。RTX 5080 平均 60.02 FPS，滚动最低 59 FPS，RTF 0.999998，无丢帧或指令丢失，35,000 帧重新积分一致。证据在 `virtual-drive/`、`virtual-summary.txt` 和 `virtual-replay.json`。实体手柄的加速档操作手感仍待复核。
- 原生回归用 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 4 --output-on-failure`，对 build-ui 同样执行，65/65 和 66/66 通过。新增 Inputs.SportSpinCornerAndDisconnect。按 README 编译并运行接口自测通过。两控制器各用 `./build/traybot test --stage M3 --controller mpc --headless --out <新目录>` 和 classical 复测 low、nominal，均通过。短立柱限幅调整后，再次验证旧档重积分，四个自动工况复跑的回放摘要与调整前一致，见 `legacy-final.json` 和 `post-m3.log`。`python tools/reproduce.py audit` 核对 10,476 条历史归档计划及指标，并未重跑历史全量。保留原始失败与最终统计，部分大 CSV 使用 zstd 压缩。
- 从工程根目录复现本地专项可用 `a=run/pad-speed-GStrZUNJ`，然后 `bash "$a/link.sh" && python "$a/final.py" repeat`，需已有原档输入和 NumPy。仅使用代码仓库时可执行 `ctest --test-dir build -R Inputs.SportSpinCornerAndDisconnect --output-on-failure`。下一条实体手柄复测命令为 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90`，最后 5 秒松杆。

### 2026-12-20 实体 Xbox 加速档复测

已完成 90 秒实体手柄操作。默认 830 mm 固定质量、种子 0、平地、V2。运行 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90 --out run/xbox-sport-RQZOmLJn/drive`。以下证据相对 `run/xbox-sport-RQZOmLJn/`。

- 5,402 次采样中 5,051 次非零。路程 83.45 m，实测速度范围 −2.006 至 2.017 m/s，偏航角速度 −2.019 至 2.003 rad/s。球 RMS 12.28 mm、峰值 40.08 mm，最大倾角 9.21°，无碰框、落球、倒地、力矩饱和和指令丢失。RTX 5080 平均 60.01 FPS，滚动最低 59 FPS，RTF 0.999999。见 `summary.txt` 和 `drive/metrics.json`。
- 最后回中在 88.853 秒，90 秒到时仍有 1.151 m/s。原局重积分 90,000 帧完全相同，见 `replay.json`。另用 `python run/xbox-sport-RQZOmLJn/stop.py` 保留原输入和 MPC 截止事件，回中续算 4 秒，逐字节比对原 90,000 帧一致。90.943 秒起速度与偏航绝对值持续低于 0.05 m/s、0.05 rad/s，松杆至停稳 2.09 秒，末秒球最大偏移 2.41 mm。续算见 `stop.json` 与 `stop.csv`，单列于实测窗口之外。
- 下一条复现命令为 `./build/traybot replay --run run/xbox-sport-RQZOmLJn/drive --verify --headless --out run/xbox-sport-recheck`，输出目录需为新目录。

### 2026-12-20 手柄控制跟随相机

右摇杆调整相对车头的水平角和俯仰，LT 拉远，RT 拉近，R3 恢复默认跟随，Y 循环六个预设。左杆与相机同时采样，仅左杆生成驾驶指令。右杆圆形死区 15%，扳机 5%。渲染线程按单调时钟积分，平滑时间常数 45 ms，单次最大间隔 50 ms。暂停可调视角。相机不写入运动命令和物理回放，操作次数保存在 graphics.json 的 gamepad_camera。

- 本地证据为 `run/camera-UfC2GVbG/`。使用 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 5 --output-on-failure`，对 build-ui 同样执行。无窗口 65/65，图形 68/68。关闭 SDL 的 pad.cpp 编译通过。SDL 虚拟手柄验证驾驶独立、死区、方向、缩放、断连、R3 复位、Y 长按防连跳。独立检查 30、60、120 FPS 下满杆一秒回中后转角均为 135°，长帧限幅及视角边界通过。
- 实体 Xbox 用 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90 --out run/camera-UfC2GVbG/drive`，830 mm 固定质量，平地，种子 0。水平与俯仰分别记录 828、577 帧，LT 和 RT 分别 71、40 帧，Y 切换 7 次。R3 无按下事件，实体复位尚未验证。RTX 5080 实时率 0.999999，平均 60.01 FPS、滚动最低 59 FPS，高于 30 FPS。见 `drive/graphics.json`。
- 行驶 55.42 m，球 RMS 11.16 mm，峰值 38.26 mm，最大倾角 9.25°，无碰框、落球、倒地、饱和和指令丢失。末秒平均绝对速度 0.00167 m/s、偏航角速度 0.00016 rad/s。见 `summary.txt` 与 `drive/metrics.json`。无窗口重积分 90,000 帧完全相同，见 `verified.json`。下一条复测命令为 `ctest --test-dir build-ui -R Gamepad --output-on-failure`。实体可按上面的命令改用新输出目录，调整后按下右杆确认复位。

### 2026-12-20 主分支使用与报告恢复

仓库首页、工程手册、运行方案和验收说明已补充手柄驾驶与镜头控制。Git 只提交源码、配置、测试和文档。前文 `run/pad-speed-*`、`run/xbox-*`、`run/camera-*` 是本机调试和实测目录，未加入历史证据包。主分支的报告下载改用 HTTPS 和 curl，沿用 `TrayBot-V1-V2.sha256` 校验，并保留 `--archive` 离线入口。

- `PYTHONPATH=tools python3 tests/restoration.py -v` 通过 6 项。用 `python3 tools/restore_reports.py --archive` 指定已校验的发布包，再次安装时补齐 0 项，未覆盖现有文件。`python3 tools/reproduce.py audit` 对齐 10,476 条记录。这是历史记录核对，不计作新增仿真。
- 复测 `ctest --test-dir build -R Inputs.SportSpinCornerAndDisconnect --output-on-failure` 与 `ctest --test-dir build-ui -R Gamepad --output-on-failure`，1/1 和 3/3 通过。日志位于 `run/camera-UfC2GVbG/`。从新检出目录复现整套构建和报告恢复的命令为 `bash restore.sh --apt --gui --reports`。

## V2.1 开发

### M0 基线与 M1 归因

冻结提交 `a09453a` 及本机 `run/v21/base-cli`、`freeze.sha256`。在项目根目录运行 `python tools/reproduce.py audit` 核对 10,476 条历史计划与指标，`python tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/v21/base-route` 重新积分一致。复核 V2 的三批 recovery 记录，保留原工况和阈值。2,619 局中 457 局失败，按终止原因或首个不可挽回的评分项分为碰框 104、倾角越界 102、触地 50、速度 145、球距峰值 54、偏航 1、未覆盖路段 1。109 局仅速度未过。明细在 `run/v21/failures.csv`。

用 `PYTHONPATH=tools python run/v21/samples.py` 复跑 6 组单轮撞台，逐帧摘要与历史一致，保留在 `run/v21/original/`。10 mm 左轮凸台、1.8 m/s、种子 2201、1 ms 时，约 5.25 s 双轮离地，5.36 s 右轮着地而左轮仍失载，车速随后降至 1.44 m/s 又升至 2.3 m/s，固定窗口 MAE 超过 0.1 m/s。下一步固定场景对照扰动、接地力矩分配及滤波。原始评分窗口和扭矩限制不变，无地形预知，不启动强化学习。

### M2 估计与预测、M3 冲击恢复候选

新增独立的 `--controller mpc21`，在光幕采样时刻融合托盘 IMU 的速度及位移增量。光幕失效与丢失门槛不变。转弯时在预测和执行中同时补偿托盘支点运动。按相同的驾驶输入做闭环对照，用 `drive --headless --inputs DIR --duration-s 90 --drive-profile sport` 重放指令。初版只融合 IMU 时，标称平地球距 RMS/峰值 2.55/7.74 mm，第一段 Xbox 加 4 秒停车为 10.43/30.41 mm，证据在 `run/v21/fused-m3`、`run/v21/fused`。

`bash run/v21/next/start b4` 等本机参数对照覆盖转弯、手柄、混合路与单轮撞台，见 a4～a8、b3～b6 的 CSV。旁路修改未进入交付。高速单轮冲击时直接加大轮端差速权重会牺牲速度，多组 2.6 m/s 仍碰框。候选采用托盘 39 rad/s、冲击横滚 32 rad/s、位置代价尺度 4.5 mm、纵向位移误差限幅 100 mm。估计到接近边缘或关节余量不足时，Sport 逐步收小手柄请求，仍保留原指令。用 `cmake --build build --parallel` 编译并冻结 `run/v21/rc`，启动 `python tools/v21.py --jobs 16 --tmp /dev/shm --exe run/v21/rc --out run/v21/all`。全部工况按旧模型摘要逐局核对，不以抽样替代通过率。

### M4 驾驶场、M5 显示和首轮回归

首轮候选 45,624,628 个积分步，2,182/2,619，通过数比 V2 多 20，新增 35、退步 15。常规 567/567，混合路 1.2 m/s 为 15/16，过障段平均 5.160 mm。12°、20 mm 路段偏航 MAE 0.1016 rad/s 超出 0.10。保留 `run/v21/all/cases.csv` 并继续对照。使用 `bash run/v21/flat.sh run/v21/flat run/v21/rc`，M2 5/5、M3 标称 1.634/5.488 mm、M4 20/20，压力与双模式扫高通过。90 秒两段手柄指令 6.10/18.34 和 5.65/20.32 mm。第一段末秒仍运动，不算停车。

`build/traybot drive --headless --duration-s 16 --inputs run/v21/up --controller mpc21 --terrain arena --spawn slope --out run/v21/hill`，车轴从约 110 mm 上升到 302 mm 后下降。其余车道执行 `python tools/arena.py --jobs 4 --tmp /dev/shm --out run/v21/lanes`，11/11 到时，混合道最大横移 1.30 m，不能声称每个单轮障碍都已命中。场地测试首次在单轮台的两轮之间取样，正确读到平地，修正了测试探针位置并加入另一侧保持平地的检查。构建 build-ui 并运行 CTest 70/70。用 `bash run/v21/gui.sh run/v21/gui` 验证 Tab 复位，原局记 reset，第二局从坡道起点重开，未获得窗口焦点，键盘缓停生效，不能算作驾驶。GPU 为 RTX 5080，11 秒平均 59.82 FPS，滚动最低 56 FPS。下一步检查新参数、驾驶和长时运行。

### M6 控制对照与二轮回归

- 保留第一轮的失败，`run/v21/next/b12.csv` 在相同 18 条组合路上比较 21 组。将受扰时偏航误差增益由 11 增至 14，单轮卸载时的差速折减系数从首轮 0.33 回调至 0.27，负载变化时附加俯仰参考速率由 0.6 增至 0.9 倍。以 50 ms 行程设置 90～125 mm 的纵向累计位置误差上限。正式程序在原 16 条 1.2 m/s 复合路全过，整局与过障段平均 RMS 为 3.216 与 4.772 mm。见 `run/v21/short2`。
- `python tools/v21.py --jobs 15 --tmp /dev/shm --exe run/v21/rc2 --out run/v21/all2`，原始清单、种子与步长，45,666,774 步，常规及交叉 567/567。总计 2,179/2,619，新增 29 局、退步 12 局，未达到 90%。失败主因按终止原因优先再按首个评分项，速度 134、碰框 105、倾角 104、倒地或车体触地 50、球距峰值 44、偏航 2、覆盖 1。通过原有评分线且过障 RMS 较低优先，放弃首轮多通过的 3 局净数优势。逐局表在 `reference/v21-road.tsv`，原 CLI 生成逻辑在 `tools/reproduce.py`。
- `MPC=mpc21 BIN=run/v21/release/traybot bash tools/mpc-acceptance.sh run/v21/complete` 干净目录 25 条命令通过。M2 5/5、M3 低速及标称全释放通过，标称 1.634 / 5.488 mm，速度和偏航 MAE 分别 0.00458 m/s、0.00540 rad/s，末秒 0.00126 m/s。M4 种子 0～19 两步长均 20/20，压力、测量扰动、双模式扫高及 6 次重积分通过。首轮日志与指标已精简，保留原始失败和必要复验入口。

### M6 自由驾驶与保护

- 用 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e build-ui/traybot drive --controller mpc21 --input gamepad --drive-profile sport --terrain arena --spawn slope --screenshot --duration-s 90 --out run/v21/xbox`。实际换区后第 8 局 `reset-7` 在 28.298 s 碰框，峰值 202.79 mm。用旧候选 `run/v21/rc2 replay --verify --run run/v21/xbox/reset-7 --out run/v21/hitverified` 保留实时求解时序，28,298 帧一致。只施加相同运动输入、同步求解时峰值 127.65 mm，不能当作同一碰撞。对照脚本 `run/v21/shock.sh`，指令 1.75、1.9 m/s 均在末组碰框，1.6 m/s 也有 127.44 mm 峰值。
- 增加 Sport 连续冲击和横坡保护。垂向比力偏离重力超过 4 g 或估计横滚超过 0.055 rad 后，按正常加速度和加加速度回到标准档上限，5 s 无再触发后用 2 s 恢复。输入不变，单列 guarded_s，不修改原自动评分。行驶时间相同可能少走十几米，另开延长指令组并核对实际轮迹。复测命令为 `python tools/arena.py --profile sport --speed 1.9 --traverse --out run/repeat-arena-21`。
- 使用同一实体 Xbox 命令，改为 `--spawn step --out run/v21/xbox2`。第二次凸台实驾 `reset-2` 行驶至 53.83 m，轮迹对中 12/15，RMS/峰值 7.30/38.98 mm，39.73 s 保护，RTF 1.000，平均 59.47 FPS、滚动最低 50 FPS，RTX 5080。结束为手动复位，单列失败。此轮在最终停车处理的起步隔离前运行。
- `python tools/standstill.py --out run/v21/still` 检查从静止释放及先行驶再停车。停稳后 20～30 s 俯仰峰峰值，1 ms 步长下 V1 0.0311°，V2 0.0555°，V2.1 原方案 0.1242°。0.5 ms 仍有 0.123°。按 `run/v21/idle/second.log` 对照，在手动驾驶回零后仅近平衡状态收小 MPC 运动增量和托盘修正，保留 LQR、负载补偿和保护。初步 0.0223°。后续将其限于曾收到驾驶请求的情形，避免改变起步前状态。物理模型仍无独立电机侧、齿隙、齿轮弹性及电流环，不能给出实机静态抖动结论。

### M6 电机响应和高速失效复核

- 第二轮实驾 `run/v21/xbox2/reset-3` 的 5 s 保护在凹槽末段失效，34.909 s 碰框，峰值 189.61 mm。保留与上一局一致的旧执行文件及 `run/v21/ui-replay-{2,3}/replay.json`。延长到 7 s 后，原手柄输入另加回零，凹槽只走到 44.29 m。改为显式 `--impact-guard` 后可单独比较，不计入默认控制成绩。原越界遗漏已修复，任一轮心出界立即判失败，`run/v21/pit-edge` 38.817 s 复现。另开一组在 35.6 s 松杆，保留越界局。
- 固定两轴力矩上限及速度降额，仿真层增加可选一阶转矩响应。用上一拍实际转矩在 1 kHz 电机时钟更新，零时间常数为原模型。单测覆盖复位、半步保持和左右轮隔离。指令 `build/traybot road --controller mpc21 --terrain step --side left --relief-mm 10 --target-mps 1.9 --gimbal-tau-ms 5 --out run/lag-example` 及回放重积分一致。
- `for s in 1 .5; do python tools/gimbal.py --exe run/v21/no-guard --jobs 9 --tmp /dev/shm --dt "$s" --out "run/v21/lag$s"; done`。830 mm、固定立柱、种子 0、左轮 10/15 mm 凸台和凹槽，1.2/1.9 m/s，时间常数 0、2、5、10、20 ms。两种步长各 35/40，全部覆盖目标，失败全为 1.9 m/s 左轮 15 mm 凸台碰框。1 ms 步长下该工况两轴最大跟踪误差由 5.45° 增至 6.36°，最大实发力矩在 1.91～2.18 N·m，云台请求未削顶。时间常数是假设值，未做电机实测辨识。
- 关闭额外驾驶保护的对照 `run/v21/adapt/base`。1.9 m/s 直行，凸台、凹槽均碰框。凸台最后一次单轮冲击中有悬空轮超速、再接地偏航放大、横滚与球横向速度反转。单独压制空转削弱反作用力矩，`run/v21/adapt/four.log` 中 18 组该类修正均未救回凸台。后续按相同指令和相同目标覆盖复测，另列未调参速度。

### M6 冲击恢复定版

- Sport 默认关闭额外降速。以 500 Hz 更新侧倾趋势、轮速可信度及垂向振动强度。失载且侧倾时降低速度误差的反馈权重，保留俯仰和角速率反馈。侧倾稳定后按短时积分的航向和侧偏恢复，驾驶者明确转向时撤掉侧偏项。持续强振动时提高托盘对车身横滚角速率的补偿系数。通过 `--impact-guard` 单独启用 7 s 保护，紧急失测和越界保护仍在。
- `python tools/arena.py --profile sport --speed 1.9 --out run/v21/result-sport --jobs 8 --tmp /dev/shm`，种子 0，1 ms。对照 `run/v21/adapt/base`，凸台及凹槽从碰框转为到时，实际 44 m 过障段均速 1.900 / 1.891 m/s，峰值 73.11 / 74.74 mm。轮迹对中 11/15、12/15，原有紧急保护 0.47 / 0.28 s，附加保护均 0 s。相对 V2 在凸台、凹槽和凹坑均多中目标，球距峰值也更大。半步长峰值 106.01 / 146.82 mm，不能按完整过障达标报告。实驾第一轮失败指令重新同步求解至 35 s，RMS / 峰值 16.84 / 95.77 mm，改变了轮迹及求解时序，仅为对照。
- `PYTHONPATH=tools python run/v21/rough-verify` 和 `PYTHONPATH=tools python run/v21/rough-long`。19 个碎石相位以 0、1、10、42、100、150、200、250、300、350、3、30、70、110、180、220、270、330、360 为种子。持续振动补偿使高速到时数从 5 变为 8，仍碰框 11 局，全部峰值超过 100 mm。标准档完整行驶 19/19，峰值达标 16/19。Sport 开保护并延长至 41.5 s 松杆可行驶至结束 19/19，峰值达标 17/19。报告包括失败和少走的里程。公共脚本以 `--spawn gravel --seed N` 选择同一工况。驾驶场 138 条明细在 `reference/v21-arena.tsv`，云台 80 条在 `reference/v21-gimbal.tsv`，正式程序复跑两步长与之前逐字节一致。

### M7 交付复测

- `cmake --build build --parallel`、`ctest --test-dir build --parallel 4 --output-on-failure` 73/73，桌面版和全新目录 `run/v21/fresh-build` 各 76/76。配置命令 `cmake -S . -B run/v21/fresh-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" -DTRAYBOT_GUI=ON -DBUILD_TESTING=ON`。日志 `run/v21/rebuild.log`。用新目录程序执行 `MPC=mpc21 BIN=run/v21/fresh-build/traybot bash tools/mpc-acceptance.sh run/v21/accept-final`，25 条验收命令全部符合预期，包括失败对照。运动接口自测和 V1/V2 各 3 局重新积分通过，见 `run/v21/previous-final`。
- 标称 M3 及 M4 结论保持。两次完整自动复测 `run/v21/all2/evidence.tsv`、`run/v21/final/evidence.tsv` 与 `reference/v21-road.tsv` 字节一致。调整手动驾驶及增加默认关闭的电机滞后后，`PYTHONPATH=tools python run/v21/strata` 分层复验 137 局、2,104,341 步，包含 29 局新增通过、12 局退步及全部 1.2 m/s 复合路线，逐帧摘要全部匹配。全量仍为 2,179/2,619，未达到 90%。复测入口 `python tools/v21.py --verify --jobs 8 --out run/repeat-roads21`。
- `bash run/v21/compare.sh build/traybot run/v21/real-input` 用两段完全相同的输入比较 V2 和 V2.1。第一段 90 s 球距 RMS 12.28 → 5.92 mm，在 10 mm 内的时间占比 57.54% → 90.73%。第二段 11.16 → 5.74 mm。第一段需要额外 4 s 确认停车，续算末秒 0.0014 m/s。`python tools/standstill.py --out run/v21/idle-final` 两步长停车俯仰峰峰值 0.02230° 和 0.02285°。电机齿隙、轴系弹性和硬件抖动未建模，未实测。
- `build-ui/traybot drive --controller mpc21 --terrain arena --spawn step --drive-profile sport --input keyboard --screenshot --duration-s 12 --out run/v21/window-final`。RTX 5080，平均 59.90 FPS、滚动最低 57，实时率 0.99999，3 类丢帧均 0，`run/v21/window-verify/replay.json` 一致。手柄实驾见 M6，定版后仅重施运动指令，未再手动驾驶。早期用 `LD_PRELOAD="$PWD/build-ui/libclock_step.so"` 注入系统时钟负跳变，16 s 实时率 0.999994，`run/v21/clock-replay/replay.json` 16,000 帧一致。
- 复现方法与边界见 `docs/V21.md`。当时 `run/v21/` 约 1.6 GiB。实驾原始记录与中间失效轨迹已在收尾时重新整理，见[本地归档](../../Restore.md#v21-诊断与本地归档)。下一条高难度复现命令为 `python tools/arena.py --spawn gravel --profile sport --speed 1.9 --seed 1 --out run/repeat-gravel-1`，预期碰框。后续重点为连续强颠簸、单轮高速撞击与实物传动参数辨识。
