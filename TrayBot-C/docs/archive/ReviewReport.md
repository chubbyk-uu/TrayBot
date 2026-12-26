# TrayBot 项目全面技术审核报告

> **历史审核，2026 年 12 月 21 日。** 本文针对提交 `51c386f`，保留当时的问题编号、判断和复测建议。查看处理结果请读[第一轮修复](../ReviewFixes.md)和[逐项复查](../AuditFollowup.md)。当前测试命令见[测试与回放](../Testing.md)。

- **审核对象**：`TrayBot` 仓库及核心工程 `TrayBot-C/`（基于提交 `51c386f`）
- **审核日期**：2026-12-21
- **审核范围**：机械参数与 Python/C++ 建模一致性、MuJoCo 仿真与调度、核心控制/状态估计/MPC/QP/光幕与接触估计、评估与回放记录、OpenGL GPU 渲染/ImGui 面板/手柄输入、CMake 构建与依赖脚本、Python 批测工具链、自动化测试覆盖度及文档一致性
- **基线验证实测**：
  - 无窗口 CTest：`build` **88/88** 通过
  - 桌面版 CTest：`build-ui` **91/91** 通过
  - Python 机械设计测试：`python3 -m unittest -v test_design` **8/8** 通过
  - Python 回归与工具测试：`PYTHONPATH=tools python3 -m unittest discover -v -s tests -p '*.py'` **39/39** 通过
  - Python 全量语法编译：`python3 -m py_compile *.py tools/*.py tests/*.py` 通过
  - C++ 静态分析：`cppcheck --enable=warning,performance,portability --std=c++20` 无错误与告警（仅 4 条轻微值传递建议）

---

## 1. 总体评价与问题统计

### 1.1 工程亮点（已核实达标的关键设计）

在进入问题清单前，先明确本项目做得非常扎实的工程实践：

1. **清晰的架构与真值隔离**：`tb_core` 严格独立于 MuJoCo、UI 和 Python；`Observation`、`BallFilter`、`SupportObserver`、`Planner::Request` 均未泄漏任何物理真值、未来参考指令或地面几何信息；`Stamp::usable()` 严格校验采样与可用时间戳因果关系。
2. **严谨的实时与内存纪律**：无锁单生产者单消费者队列 `Ring<T>` 的 `acquire/release` 内存序正确；`Recorder::consume()` 的退出栅栏逻辑可靠；`Predictive::State` 后台 `std::jthread` 位于成员末尾确保析构先停线程；MuJoCo `mjModel`/`mjData`/`mjVFS` 与 OpenSSL `EVP_MD_CTX` 均采用 RAII 托管，无常规路径泄漏。
3. **扎实的物理与几何建模**：光幕有限 400 mm 线段求交（`src/curtain.cpp`）、逐轮承载刚体动力学推导（`src/contact.cpp`）、云台重力与平动惯性前馈、Python 与 C++ 之间的 LQR/惯量/SAT 间隙一致性格外完整。
4. **良好的实验方法论**：明确区分常规集与极限探索集，保留留出盲测清单与指纹，记录失败局与退步对照，不篡改基线或放宽门槛。

### 1.2 发现问题汇总

按严重程度统计，本次审查共确认 **4 项 Critical**、**15 项 High**、**21 项 Medium** 及 **10 项 Low** 问题：

| 模块领域 | Critical | High | Medium | Low | 合计 |
|---|---:|---:|---:|---:|---:|
| 核心控制、估计、MPC、QP 与光幕/接触 | 0 | 4 | 6 | 3 | 13 |
| 仿真引擎、物理建模、调度、评估与回放 | 2 | 5 | 5 | 4 | 16 |
| UI、GPU 渲染、场景、手柄与 WSL 图形 | 1 | 4 | 5 | 1 | 11 |
| 构建系统、测试覆盖、脚本工具链与文档卫生 | 1 | 2 | 5 | 2 | 10 |
| **合计** | **4** | **15** | **21** | **10** | **50** |

---

## 2. Critical（严重）问题明细

### [C-1] 按 `TrayBot-C/README.md` 运行 `check_design.py --out run/h780` 会直接破坏 CTest（`Assembly.Golden`）

- **位置**：`TrayBot-C/README.md:228`、`TrayBot-C/check_design.py:163`、`TrayBot-C/tests/sim.cpp:11-21`
- **代码证据**：
  - `TrayBot-C/README.md:228` 指导用户运行：
    ```bash
    python check_design.py --height-mm 780 --mode linear_density --out run/h780
    ```
  - 默认切到 D250 后，`check_design.py:163` 会按 `d250` 生成 15.467 kg、轮径 250 mm 的 `run/h780/detail.json`。
  - 但 `tests/sim.cpp:12-20` 中的 `Assembly.Golden` 存在隐式文件系统副作用：
    ```cpp
    auto c = readJson("traybot.json"); // 原车 base 参数
    auto cases = readJson("results/detail.json");
    if (fs::exists("run/h780/detail.json"))
        cases.push_back(readJson("run/h780/detail.json").at(0));
    ```
- **影响**：全新克隆时因 `run/h780` 不存在，CTest 表面通过；一旦开发者按 README 执行离线校核，后续所有 `ctest` 均在 `Assembly.Golden` 稳定失败。
- **修复建议**：
  1. 移除 `Assembly.Golden` 对可变运行目录 `run/h780/detail.json` 的读取依赖（`tests/sim.cpp` 已有 `Assembly.IndependentHeight` 独立验证 780 mm/781.25 mm），或在解析时检查并应用对应 `hardware` 配置。
  2. 在 `TrayBot-C/README.md:227-228` 和 `docs/Restore.md:118-119` 中明确说明与 `results/` 对照需加 `--hardware base`。

### [C-2] `Environment::deliver()` 在半步长下破坏步长无关性，且 `sample()` 触发的 `End::Numeric` 会丢失终止帧与事件

- **位置**：`TrayBot-C/src/experiment.cpp:104-106, 121-122, 169-174, 417-422`
- **代码证据**：
  ```cpp
  // src/experiment.cpp:169-174（每次物理步 dt 均执行 sample()）
  if (p.enhanced && due.imu_encoder && scenario.stage != Stage::M1)
      filter.observe(p, obs.sensors.tray, obs.now_us);
  if (scenario.stage != Stage::M1)
      deliver();
  ```
  ```cpp
  // src/experiment.cpp:417-422（integrate() 末尾）
  if (sink)
      sink->write(frame);
  ...
  if (end == End::None)
      sample(); // 可能在此置 end = End::Numeric（队列满或 Arrival::Future）
  ```
- **影响**：
  1. **违反 `dt` 无关性约定**：当 `--jitter-ms > 0` 或 `latency` 非 1 ms 整数倍（如 `available_us = 5500 us`）时，`dt = 0.5 ms` 会在 `t = 5500 us` 提前交付光幕帧，使其早于 `t = 6000 us` 的 `filter.observe()` 更新球状态；而 `dt = 1.0 ms` 则在 `t = 6000 us` 先执行 `observe()` 再 `deliver()`，导致 `mpc21` 的惯性预测增量及 `ir_delivered` 时标随积分步长变化。
  2. **丢失数值故障记录**：若 `sample()` 在 `sink->write(frame)` 之后将 `end` 设为 `End::Numeric`，循环即退出，`frame.end` 保持 `End::None`，且 `events.csv` 永不记录 `end,numeric`（`Recorder::close()` 仅补写 `Reset`/`Takeover`）。
- **修复建议**：将 `deliver()` 限定在与 `dt` 无关的传感器/执行器节拍（如 `due.actuator` 或 `due.imu_encoder`）上并固定与 `filter.observe()` 的相对次序；在 `Recorder::close()` 中对 `End::Numeric` 补写终止事件，或将 `sample()` 移至步首/正确传播终止状态。

### [C-3] `replay --verify` 存在确定性断裂与防篡改绕过缺口

- **位置**：`TrayBot-C/src/run.cpp:86-99, 221-224`、`TrayBot-C/src/batch.cpp:74-112`、`TrayBot-C/src/mpc.cpp:395-401`
- **代码证据**：
  1. **未记录异常中止**：`src/run.cpp:221-224` 中 `if (live->stop.load()) env.interrupt(End::Takeover);` 直接打断仿真却未向 `inputs` 写入 `Action::Takeover`，导致后续 `replay --verify` 不会在对应时刻停止而是继续积分至超时失败。
  2. **`mpc.csv` 解析脆弱**：`src/run.cpp:89-96` 使用 `line.ends_with(",submitted")` 与 `line.ends_with(",1")` 且未去除 `\r`（对比 `InputLog::load()` 显式处理了 `\r`），Windows/WSL 下 CRLF 换行会导致所有截止事件被静默跳过；且直接按行序下标 `r.obs.now_us / 10000` 查表，未核对第 0 列 `t_us`，缺行将导致后续全部错位。
  3. **哈希校验可绕过**：`src/batch.cpp:80-84` 仅在 `metrics.json` **包含** `inputs_sha256` / `mpc_sha256` 字段时才校验文件哈希，但 `runCase` 在 `--verify` 中无条件加载这两个文件；删除 `metrics.json` 中的对应键即可绕过篡改检测，且未交叉核对 `manifest.json` 与 `metrics.json` 中的 `model_sha256` 和 `trial`。
- **修复建议**：`live->stop` 触发时向 `inputs` 补录 `Action::Takeover`；解析 `mpc.csv` 时去除 `\r` 并按列解析校验 `t_us`；`replay()` 在 `inputs.csv` 存在或 `useMpc` 为真时强制要求对应 SHA-256 字段，并交叉比对 `manifest.json` 与 `metrics.json` 的核心字段。

### [C-4] `dashboard.cpp` 字体加载未检查空指针，缺少系统字体或移动二进制后直接段错误

- **位置**：`TrayBot-C/src/dashboard.cpp:45, 331-348`、`TrayBot-C/CMakeLists.txt:91`
- **代码证据**：
  ```cpp
  auto font = [](const char *custom, const char *backup) {
      std::string file =
          fs::exists(custom) ? std::string(custom) : std::string(TB_FONTS) + "/" + backup;
      return ImGui::GetIO().Fonts->AddFontFromFileTTF(file.c_str(), 18);
  };
  regular = font("/usr/share/fonts/truetype/lato/Lato-Regular.ttf", "Roboto-Medium.ttf");
  ```
  `CMakeLists.txt:91` 将绝对构建目录 `TB_FONTS="${IMGUI}/misc/fonts"` 编入二进制。`Canvas::button()` 第 45 行直接解引用 `regular->CalcTextSizeA(...)`。
- **影响**：在非 Ubuntu 发行版、未安装 `fonts-lato` 的主机，或将编译产物脱离 `.deps` 目录单独部署时，`AddFontFromFileTTF` 返回 `nullptr`，界面启动首帧即触发空指针解引用崩溃（Debug 下直接触发 ImGui 断言）。
- **修复建议**：加载前检查 `fs::exists(file)`，失败时安全回退至 `io.Fonts->AddFontDefault()`，并确保 `regular` 和 `bold` 永不为 `nullptr`；可同时提供相对可执行文件目录 `$ORIGIN/../share/fonts` 的字体查找路径。

---

## 3. High（高优先级）问题明细

### A. 核心控制、动力学模型与数值求解

#### [H-1] 旋转坐标系中滚动实心球动力学遗漏 `5/7` 与 `12/7` 转动惯量因子
- **位置**：`TrayBot-C/src/mpc.cpp:216-220`、`TrayBot-C/src/curtain.cpp:58-60`
- **证据与推导**：
  两处代码对旋转托盘（偏航角速度 $\omega$）下的球心相对加速度写入了质点系数 `2 * w * v`、`w * w * xy`、`yawAccel * xy`。但对于转动惯量 $I=\frac{2}{5}mR^2$ 的无滑滚动实心球，在旋转系内联立平动牛顿方程与角动量方程 $\dot{\boldsymbol{\omega}}^{\text{world}} = \dot{\boldsymbol{\omega}}^{\text{rel}} + \boldsymbol{\Omega}\times\boldsymbol{\omega}$ 可得精确相对加速度（等价于经典转盘滚球惯性系回旋频率 $\frac{2}{7}\Omega$）：
  $$a_x = \frac{5}{7}(g\alpha_x - a_{O,x}) - h_{\text{ball}}\ddot{\alpha}_x + \frac{12}{7}\omega v_y + \frac{5}{7}\omega^2 x + \frac{5}{7}\dot{\omega} y$$
  $$a_y = \frac{5}{7}(g\alpha_y - a_{O,y}) - h_{\text{ball}}\ddot{\alpha}_y - \frac{12}{7}\omega v_x + \frac{5}{7}\omega^2 y - \frac{5}{7}\dot{\omega} x$$
  当前实现将向心项和偏航角加速度项**高估 40%**，科氏项**高估 16.7%**，在 Sport 2 rad/s 转向和蛇形工况下同时影响 `BallFilter` 惯性预测与 MPC 400 ms 预测精度。且 `tests/core.cpp:140-156` 仅测试了 `gyro = {1, 0, 0}`，未覆盖 `gyro[2] != 0`。
- **修复建议**：两处系数修正为 `(12. / 7) * w * v` 与 `(5. / 7) * (w*w*xy + dw*xy)`，并在 `tests/core.cpp` 补充偏航旋转滚球解析单测（注意涉及历史轨迹对照时需评估基准版本策略）。

#### [H-2] 轮端负载补偿、冲击扭矩分配及 MPC 偏航模型按原车（4 N·m / 220 mm）硬编码，未随 D250（8 N·m / 250 mm）缩放
- **位置**：`TrayBot-C/src/control.cpp:335, 384-386, 430, 486-494, 511, 520, 535, 542`、`TrayBot-C/src/mpc.cpp:89, 151, 159, 439`
- **证据**：
  - `loadCompensation` 与 `mpc.cpp` 将负载拒收阈值硬编码为 `12`，净补偿上限硬编码为 `6.0`（`mpc.cpp:439` 为 `7.`）。D250（15.8 kg，`r = 0.125 m`，双轮 16 N·m）在 20° 上坡静态阻力矩已达 $mgr\sin 20^\circ \approx 6.63\text{ N}\cdot\text{m} > 6.0\text{ N}\cdot\text{m}$，陡坡存在系统性稳态欠补偿。
  - `trimLimit = 2.8`（原车 70%，D250 仅 35%）、冲击差动上限 `5.5 + extra`、滞空俯仰项 `9.`、空转阻力门槛 `1.5` 均未随 `p.wheel.limit` 缩放。
  - 偏航反馈增益（`.85/.75/.11/10/11/14/15`）及 MPC 偏航递推 `deltaOmega = .017 * yawError + 1.05 * (yaw - prevYaw)` 仍沿用原车（`r = 0.11 m`）V1 辨识值，未按 D250 的轮径 `0.125 m` 与偏航惯量缩放。
- **修复建议**：将上述限幅与阈值按 `p.wheel.limit` 与 `p.r * p.mass * p.g` 参数化；偏航增益与 MPC 偏航一阶模型随底盘几何与惯量解析派生。

#### [H-3] `solveLqr()` 缺少 `NaN/Inf` 与正参数校验，异常输入可致缩放循环死循环
- **位置**：`TrayBot-C/src/lqr.cpp:7-22`
- **证据**：`if (out.D.determinant() <= 0 || out.D(0, 0) <= 0)` 无法拦截 `NaN`（IEEE 754 下 `NaN <= 0` 为 `false`）；当 `r == 0` 或输入含 `Inf` 时，`gen` 含 `Inf`，导致 `while (gen.cwiseAbs().maxCoeff() > .125) { gen *= .5; ++squares; }` **无限死循环**。
- **修复建议**：入口校验所有标量 `std::isfinite` 且 `mass, ml, inertia, r, g, dt > 0`、`wheelI, jr >= 0`；校验 `out.D.allFinite()` 与 `gen.allFinite()`；给缩放循环加迭代上限（如 `squares < 64`）；建议 DARE 采用 Joseph 形式更新提升数值稳健性。

#### [H-4] `QP::solve()` 回溯失败空转、Armijo 容差未随大负目标缩放、末轮分解浪费算力
- **位置**：`TrayBot-C/src/qp.cpp:74-88`
- **证据**：12 次 Armijo 回溯若均未接受步长，`x` 不变却不提前退出，外层循环会用同一 `x` 重复分解求解直至耗尽 14 轮；目标值省略常数项后可为 `-1e4`~`-1e5` 量级，绝对容差 `1e-13` 远小于舍入噪声易误拒合法下降步；第 14 轮（`iteration == 13`）更新 `x` 后未检验即返回 `converged = false`，末轮 LDLT 与线搜索完全浪费。
- **修复建议**：回溯失败立即 `return out`；容差改为 `1e-12 * (1. + std::abs(out.objective))`；末轮若已不满足残差阈值则在分解前返回（或将残差校验放在迭代更新之后）。

---

### B. 仿真引擎、物理检验与评分记录

#### [H-5] M4 / `road --perturb` 初始扰动与光幕噪声复用同一随机种子流
- **位置**：`TrayBot-C/src/main.cpp:365-373`、`TrayBot-C/src/experiment.cpp:66, 77-99`
- **证据**：`perturb()` 使用 `std::mt19937_64 gen(sc.seed)` 抽取初态 4 个随机数（球半径、球方位角、车身倾角符号、光幕延迟），随后 `Environment::reset()` 再次 `rng.seed(sc.seed)` 驱动光幕抖动、丢帧与边缘误判。
- **影响**：`t = 0` 首帧光幕的抖动、丢帧与边缘误判与初始球偏、初始倾角完全共用相同随机序列，产生非物理相关性（例如初始倾角符号与首帧边缘误差强绑定）。
- **修复建议**：采用域分离种子（如 `std::seed_seq{sc.seed, 0x50455254ULL}` 与 `std::seed_seq{sc.seed, 0x5343414EULL}`），修改时注明对历史种子轨迹的影响。

#### [H-6] `Environment::truth()` 未检查 MuJoCo `d->warning` 故障标志，有限性校验不全，长时运行 `d->time` 漂移逼近阈值
- **位置**：`TrayBot-C/src/experiment.cpp:309-311`
- **证据**：仅校验 `std::isfinite(t.lean + local.norm() + t.forward + t.yaw)` 与 `std::abs(d->time - seconds(obs.now_us)) > 1e-6`，未检查 `d->warning`（`mjWARN_BADQACC`、`mjWARN_BADQPOS`、`mjWARN_BADQVEL`、`mjWARN_CONTACTFULL`、`mjWARN_CNSTRFULL`、`mjWARN_INERTIA`），未全量检查 `qpos/qvel/qacc/applied/normal` 有限性。在 CLI 允许的 `--duration-s 3600` 与 `dt = 0.5 ms` 下，浮点累加 `d->time` 漂移可达 `~5e-7 s`，逼近 `1e-6 s` 误报线。
- **修复建议**：校验关键 `d->warning[i].number == 0` 并用 `mju_isBad` 检查状态向量；对 `d->time` 容差按步数适度缩放（如 `1e-6 + 1e-12 * counts.steps`）。

#### [H-7] `Recorder` 饱和事件与 `Evaluation::minReserve` 在 `--gimbal-tau-ms > 0` 下逻辑错误且口径分裂
- **位置**：`TrayBot-C/src/record.cpp:158-161`、`TrayBot-C/src/eval.cpp:225-229`、`TrayBot-C/src/experiment.cpp:19`
- **证据**：
  1. `Recorder::consume()` 使用 `f.request != f.applied` 判定饱和事件：开启一阶云台滞后（`--gimbal-tau-ms > 0`）后，`f.applied` 几乎每拍都滞后于 `f.request`，导致 `events.csv` 全程误报 `saturation,1`；且精确浮点 `!=` 与 `Evaluation`（`|lim - req| > 1e-8`）、`Cost`（`|req - lim| > 1e-9`）三处口径不统一。
  2. `Evaluation::write()` 计算 `minReserve[i]` 时调用 `capacity(f.rates[i], req[i]) - std::abs(app[i])`：当云台力矩因滞后与新请求反向（例如高速下请求正向驱动降额为 1 N·m，而滞后实发仍为 -2 N·m 制动），会算出 `-1.0 N·m` 的虚假负余量。
- **修复建议**：抽离公共 `isSaturated(req, lim)` 统一三处判定；`minReserve` 改为 `capacity(f.rates[i], app[i]) - std::abs(app[i])`（或使用 `limited` 计算滞后前余量）。

#### [H-8] MJCF/CSV 流未固定 C Locale、XML 属性未转义，且高度场缺乏网格上限可致 OOM
- **位置**：`TrayBot-C/src/model.cpp:25-29, 114-121`、`TrayBot-C/src/road.cpp:35-46, 240-292`、`TrayBot-C/src/record.cpp:54-65`、`TrayBot-C/src/main.cpp:283-284`
- **证据**：
  1. XML 生成和 `plans`/`curtain`/`inputs` 输出未调用 `.imbue(std::locale::classic())`，若宿主机或 GUI 依赖改变全局 locale（小数点 `,`），将导致 MJCF 解析失败或 CSV 损坏；`boxes_mm.json` 的盒体名称未经转义直接拼入 XML 属性。
  2. `road --terrain rough --target-mps 3 --yaw-radps 0.6 --mesh-mm 5 --mesh-y-mm 10` 可通过合法参数触发 `halfWidth = 22`，生成 `4401 × 7001 ≈ 3080 万` 网格单元（>550 MB ASCII XML），造成内存耗尽或进程假死；当 `dy` 不整除 `halfWidth` 时，`rows()` 四舍五入会导致实际横向网格步长与 `Road::config()["dy_m"]` 不一致。
- **修复建议**：对全部 XML/CSV 流显式 `imbue(std::locale::classic())` 并校验盒体名称正则 `[A-Za-z0-9_-]+`；在 `Road::configure()` 中增加总网格单元上限（如 `2,000,000`）并记录实际生效的 `dy`。

#### [H-9] `freshDirectory()` 只读保护依赖 CWD、末尾斜杠异常、`check_design.py` 无保护；`manifest()` 未检查 `dladdr()` 返回值
- **位置**：`TrayBot-C/include/tb/run.hpp:48-54`、`TrayBot-C/src/run.cpp:21-33`、`TrayBot-C/check_design.py:165`
- **证据**：
  1. `freshDirectory()` 将 `"results"` 相对当前工作目录解析，在非 `TrayBot-C/` 目录运行时可绕过只读保护；路径末尾带 `/` 时 `dest` 末端为空，破坏 `sweep()` 目录命名。`check_design.py` 直接 `out.mkdir(exist_ok=True, parents=True)`，传入 `--out results` 会直接覆盖只读基线。
  2. `src/run.cpp:21-31` 调用 `dladdr(...)` 未检查返回值和 `lib.dli_fname != nullptr`，失败时 `digest(lib.dli_fname)` 会触发未定义行为/崩溃。
- **修复建议**：规范化去除路径末尾 `/` 并基于工程根目录锚定 `results/` 只读校验；为 `check_design.py` 补齐只读与非覆盖保护；为 `dladdr()` 添加 `require(dladdr(...) != 0 && lib.dli_fname, ...)`。

---

### C. 图形界面、线程同步与外部设备

#### [H-10] `Session::commands` 环形缓冲在慢启动或收尾写盘期间溢出，导致有效实驾被误判失败
- **位置**：`TrayBot-C/include/tb/session.hpp:19`、`TrayBot-C/src/ui.cpp:245-252, 383-418`、`TrayBot-C/src/run.cpp:261-298`
- **证据**：`Session::commands` 容量仅 `256`（60 Hz 下仅够 4.26 秒）。GUI 线程启动后即以 60 Hz 持续写入 `Action::Input`（退出/接管时还每帧重复发送 `Quit`/`Takeover`），而物理线程在 `arena` 130 万网格建模加载期间以及退出循环后保存/哈希 `inputs.csv` 期间均不消费队列；一旦耗时超过 4.26 秒，即触发 `commandDrops > 0`，`runCase` 直接判定 `valid = false, pass = false, error = "incomplete inputs"`。
- **修复建议**：在 `Session` 增加 `std::atomic<bool> accepting{false}` 仅在仿真主循环内打开接收；对 `Quit`/`Takeover` 改为边沿触发一次；仅在输入变化或低频心跳（如 100 ms）时发送 `Action::Input`。

#### [H-11] HiDPI / 分数缩放下物理像素与逻辑像素混用，导致界面裁剪与鼠标交互错位
- **位置**：`TrayBot-C/src/ui.cpp:129-133`、`TrayBot-C/src/dashboard.cpp:365-372, 495-496, 549-555`
- **证据**：`View::render()` 用物理帧缓冲尺寸 `glfwGetFramebufferSize()` 计算 `Layout`，而 `Dashboard::draw()` 将其直接用于 ImGui 布局并与逻辑坐标 `io.MousePos` 比较。在 WSLg 125%–200% 缩放或 Wayland HiDPI 下，面板被裁出屏幕且所有按钮、进度条和视角拖拽命中区域发生比例偏移。
- **修复建议**：ImGui `Layout` 使用逻辑窗口尺寸 `io.DisplaySize`（`glfwGetWindowSize`），仅在设置 `glViewport` 与 `mjrRect` 时乘以 `io.DisplayFramebufferScale`。

#### [H-12] 回放进度条拖动存在历史清空、UI 卡死、`minFps` 归零和误关窗等缺陷
- **位置**：`TrayBot-C/src/ui.cpp:286-294, 481-497, 520-526`、`TrayBot-C/src/dashboard.cpp:492-496`
- **证据**：
  1. 向后拖动进度条只读当前 1 帧，触发 `VisualState::append()` 清空 `history` 和 `trail`，右侧三张曲线与球轨迹瞬间变空；同时 `Monitor::mark()` 清空 `completions` 后立刻执行 `minFps = min(minFps, 0)`，永久污染统计。
  2. 向前大跨度拖动（如 600 s 驾驶回放）在 UI 线程同步循环调用 60 万次 `seekg/read`，导致界面严重卡死。
  3. 未暂停状态下拖到末尾直接命中 `if (t >= v.duration && !v.paused) break;` 关闭回放窗口。
  4. `v.duration == 0` 时 `s.t / v.duration` 未除零保护。
- **修复建议**：跨帧跳转时清空历史并仅按 10 ms 步幅回填 `[max(0, current - 6s), current]`（至多 ~600 次读盘）；交互拖动到达终点改为暂停而非退出；`Monitor` 在重置滑动窗后满 1 s 再更新 `minFps`。

#### [H-13] UI/GPU 错误路径泄漏、手柄无热插拔重连及 WSL Mesa 硬编码缺陷
- **位置**：`TrayBot-C/src/dashboard.cpp:324-354`、`TrayBot-C/src/gpu.cpp:133-160, 167-212, 277-305`、`TrayBot-C/src/pad.cpp:25-30`、`TrayBot-C/src/graphics.cpp:15-56`、`TrayBot-C/src/ui.cpp:99-111`
- **证据**：
  1. `Dashboard::init()` 在 `ImGui_ImplOpenGL3_Init` 失败抛异常时，`View::ready` 为 `false`，已创建的 ImGui/ImPlot 上下文与 GLFW 钩子泄漏；`gpu.cpp` 中 `shader()`/`program()`/`Gpu::Impl` 构造抛异常时泄漏 OpenGL 对象且残留 FBO 绑定；`Mesh` 自定义析构但未禁用拷贝/移动（违反 Rule-of-5）。
  2. `Pad::sample()` 在手柄瞬间断连后永不关闭重建句柄，无法热插拔恢复。
  3. `graphics.cpp` 与 `ui.cpp` 硬编码个人路径 `~/opt/agv-mesa-25.2.8/install` 及具体库名 `libgallium-25.2.8.so`；当环境变量 `TRAYBOT_MESA=""` 或 `TRAYBOT_MESA_PREFIX=""` 为空串时逻辑出错（空前缀被解析为当前目录）；7 处 `setenv()` 未检查返回值；无条件默认强制 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`。
- **修复建议**：为 GL 对象和 `Dashboard` 引入 RAII 状态追踪并禁用 `Mesh` 拷贝；`Pad::sample()` 断连时自动释放并重扫可用手柄；将空环境变量按未设置处理，并按通配符或构建收据动态识别 `libgallium-*.so`。

---

### D. 构建系统、测试盲区与脚本工具链

#### [H-14] `RUNPATH` 固化绝对源码路径，且 CTest 存在关键盲区（D250 闭环、`alloc` 钩子漏洞、回放篡改测试）
- **位置**：`TrayBot-C/CMakeLists.txt:12, 59, 101-117`、`TrayBot-C/tests/alloc.cpp:10-42`、`TrayBot-C/tests/{sim,road}.cpp`
- **证据**：
  1. `readelf -d TrayBot-C/build/traybot` 实测 `RUNPATH` 为绝对路径 `[/home/<user>/robot_ws/TrayBot/TrayBot-C/.deps/mujoco-4.2.0/lib]`（`CMAKE_BUILD_RPATH_USE_ORIGIN` 仅转换构建目录内路径，不转换源码树 `.deps` 路径），目录移动或重命名后程序无法启动；同时 `INSTALL_RPATH` 因无 `install()` 规则而无效。
  2. `tests/alloc.cpp` 仅拦截 `malloc` 与非对齐 `operator new`，**漏网 `calloc`、`realloc`、`aligned_alloc`、`posix_memalign` 及 C++17 `operator new(size_t, std::align_val_t)`**（Eigen SIMD 对齐分配路径），且 9 组分配测试全部运行在原车 `base` 上，从未测试默认 D250。
  3. 全部 88/91 项 CTest 中，**没有任何一项闭环仿真测试运行在当前默认底盘 D250（8 N·m）上**（仅 3 项静态装配/电机曲线单测和 1 项 1 帧合成单测），且**零 C++ 测试覆盖 `replay --verify` 文件篡改拒收逻辑**。
- **修复建议**：使用 `file(RELATIVE_PATH ...)` 显式设置 `$ORIGIN`-相对 `BUILD_RPATH`；补齐 `alloc.cpp` 全量 C/C++17 对齐分配钩子并加入 D250 分配测试；在 CTest 中新增 D250 闭环路测回归用例与 `replay` 篡改拒收用例。

#### [H-15] 批测报告脚本生成错误硬件命令，`archive.sh` 路径错位，`display-test.sh` 缺少 `python` 兼容
- **位置**：`TrayBot-C/tools/road_report.py:214-219`、`TrayBot-C/tools/roads.py:505`、`TrayBot-C/tools/archive.sh:4-6`、`TrayBot-C/tools/display-test.sh:16-17, 47`
- **证据**：
  1. `roads.py` 在 `plan.json` 中省略 `--hardware base`，仅在子进程执行时追加；`road_report.py:present()` 直接裁剪 `plan.json` 的 `cmd` 展示到 `report.md` 与交互网页，导致用户复制报告中的命令后**实际跑在 D250（8 N·m）而非报告对应的原车（4 N·m）上**。
  2. `archive.sh` 先执行 `cd "$(dirname "$0")/../.."` 到仓库根，再解析 `$1`，导致在 `TrayBot-C/` 下传入相对路径（如 `run/src.zip`）时写错目录或报错。
  3. `display-test.sh:47` 直接调用 `python`（而非 `python3`）且硬编码 `-isystem /usr/include/eigen3`，在标准 Ubuntu 24.04（`restore.sh --apt` 仅装 `python3`）上会跑完 10 分钟窗口采集后才在末尾报错退出。
- **修复建议**：`road_report.py:present()` 按 `metrics.json` 的硬件字段显式补足 `--hardware base`；`archive.sh` 在 `cd` 前用 `realpath -m` 解析参数；`display-test.sh` 在测试开始前即检查 `${PYTHON:-python3}` 与依赖，并用 CMake/pkg-config 获取 Eigen 路径。

---

## 4. Medium（中优先级）问题清单

| 编号 | 位置 | 问题描述与影响 | 建议处理 |
|---|---|---|---|
| **M-1** | `src/mpc.cpp:270-355, 365` | 异步 MPC 存在 1 拍（10 ms）模型-执行错拍；构造后未先 `reset()` 时 `paced` 线程未启动导致永久 `Stale`；`Predictive::reset` 声明为 `noexcept` 却内部构造 `std::jthread`（失败将直接 `std::terminate`）；后台线程用 150 µs `sleep_for` 轮询增加唤醒抖动与空载 CPU。 | 用条件变量/`atomic::wait` 取代轮询；评估是否将预测起点前推 1 拍；将线程启动移出 `noexcept` 或捕获异常降级。 |
| **M-2** | `src/curtain.cpp:40-65, 113-131` | `BallFilter::ingest()` 在校验 `b.time.valid` 前就更新 `lastSeen`，传入无效帧（如默认 `valid=false, sample_us=0`）会导致同时间戳合法帧被误判为 `Duplicate` 丢弃；零延迟下奇数毫秒帧会使次拍 `observe()` 出现 `age < 0`；固定 128 槽缓冲在 >500 Hz IMU 下短于 250 ms 重置窗。 | `ingest()` 入口先校验 `if (!s.valid) return Arrival::Invalid;`；`observe()` 保护 `age < 0`。 |
| **M-3** | `src/control.cpp:19, 53-70, 183, 346` | `Attitude::update` 将世界 Z 分量角速度 `wz` 直接积分进 ZYX 欧拉角 `yaw`（应为 `(gz*cos(roll)+gy*sin(roll))/cos(theta)`），大俯仰冲击时耦合 `gx*sin(theta)`；冲击速度预测仅用单拍 1 ms `previous_applied` 乘整个 2 ms 周期；全文件 6 处 `std::tan(pitch)` 无分母保护，`--observe-tilt` 接近 ±90° 时数值爆炸。 | 区分 `o.yaw_radps` 与欧拉偏航率 `yawDot`；对 `std::tan(clip(pitch, 1.3))` 加保护；按电机节拍积分轮矩。 |
| **M-4** | `src/control.cpp:601-618` | `trajectory()` 的 `curve()` 未对负 `s.speed` 取绝对值，`s.speed < 0` 时 `std::sqrt(v * jerk)` 返回 `NaN`；偏航加速度/加加速度硬编码 `1, 4` 未使用 `p.yawAccel`/`p.yawJerk`。 | 在 `curve()` 内统一处理符号并使用 `Params` 字段。 |
| **M-5** | `src/control.cpp:576-577` | `supportObserver` 仅在 `p.enhanced`（`mpc21`）为真时更新，非 `mpc21` 配置启用 `impactFeedback` 会静默失效。 | 改为 `p.enhanced || p.impactFeedback != ImpactFeedback::Off`。 |
| **M-6** | `src/control.cpp:249, 262, 502, 562` `src/contact.cpp:76` `src/mpc.cpp:174` | 多处硬编码阈值：球位保护 `.12`/`.055` 未随托盘净宽缩放；失载 `5.`/`9.` 未按 `p.g` 缩放；`descentDrive` 用 `> p.vNom` 导致 Sport 模式（`vNom=1.9`）几乎不触发；空转门槛 `0.01 N·m` 未随 D250 轮端总惯量（+43%）缩放；`mpc.cpp:174` 饱和截断 `additional[N]` 时未清零对决策变量的敏感度列。 | 参数化相关门槛并在仿射饱和处同步清零梯度行。 |
| **M-7** | `src/eval.cpp:325` | `Evaluation::metrics()` 仅在 `steps.n || solutions[Missing]` 为真时写出 `j["mpc"]`；若全部外环均为 `Waiting`/`Stale`/`Infeasible`（0 次迭代），`metrics.json` 会丢失 `mpc` 统计块。 | 改为汇总 `solutions[1..7]` 总和大于 0 时写出 `j["mpc"]`。 |
| **M-8** | `src/eval.cpp:13-14, 81-93` | `RoadScore::observe()` 将步末状态 `t + dt` 与步首参考 `t` 比较（与 `Evaluation` 的 `previousForward/Yaw` 不一致），引入 1 步 `dt` 相关相位偏移；横向越界检查硬编码轮半宽 `0.03 m` 而非 `wheel_width / 2`（`0.0275 m`）。 | 统一使用步首状态计分并传入实际轮宽。 |
| **M-9** | `src/main.cpp:104-122, 312, 537-554` `src/design.cpp:135` | 晚校验问题：`--duration-s 1.0005`、`--gimbal-tau-ms -5`、`--push-x-ns 100` 在创建 `--out` 目录并写出 `model.xml` 后才报错；`0` 哨兵吞掉 `--length-m 0`/`--mesh-mm 0`；`--help` 盲扫全部参数（拦截 `--out --help`）；`replay` 无故依赖 CWD 的 `traybot.json`/`boxes_mm.json`；默认 D250 切到 8 N·m 后 `--probe-drive` 报错信息未提示需 `--wheel-nm 6`。 | 校验前移至 `freshDirectory()` 之前；用 `std::optional` 区分未设参数；`replay` 跳过 CWD JSON 加载；明确 `--probe-drive` 报错提示。 |
| **M-10** | `src/design.cpp:131, 154-176, 224-225, 272` `geometry.py:29-34, 55` `check_design.py:76, 92` | `p.jointI[0]` 遗漏 `P.mass * P.center.z()^2`（当前因 `P.center.z == 0` 掩盖）；`Design::summary()` 倾角未按 `pi/2` 截断；显式 `"hardware": "base"` 被赋予 6 N·m 上限；Python 与 C++ 均只校验 `edge_left` 和 `deck.size.x/z`，漏检 `deck.size.y` 与其余三边边框及数组长度。 | 补齐对称与边界字段校验，统一 `"base"` 处理和惯量公式。 |
| **M-11** | `src/model.cpp:104-118, 171` `src/check.cpp:94-99` | 碰撞掩码硬编码 4 对配合面（`bit > 16`、`31`）；`fixed == true` 时球位相对 `T` 仍填入 `start.x/y`；`checkPhysics()` 斜面测试精确比较 `t + dt == 50000`，遇到非 50 ms 约数的合法 `dt` 会失效。 | 动态计算掩码位宽，`fixed` 球位取 `0 0`，斜面采样改 `>= 50000` 并用实测时间差。 |
| **M-12** | `include/tb/eval.hpp:57-59` `src/run.cpp:212-236, 299-301` `src/batch.cpp:189-197` | `Recorder::event()` 公开暴露并发写盘隐患；暂停超 250 ms 后恢复触发看门狗误清零驾驶指令；`runCase()` 末尾 `wall` 未除零保护；`benchmark()` 未检查 `record/0` 存在 `replay_sha256`。 | 私有化 `Recorder::event()`；恢复暂停时刷新 `last`；保护 `wallSafe = max(1e-9, wall)` 并检查哈希键。 |
| **M-13** | `src/ui.cpp:200-217, 372, 398, 412-445` `src/run.cpp:237-253` | 启动竞态短暂将 `--speed` 覆写为 `1.0`；暂停期间 60 Hz `drive` 持续灌入 `InputLog` 可致溢出判无效；`Esc` 关窗若同帧有 `restart/takeover` 会被忽略；最小化窗口仍以 60 Hz 记入 `Monitor` 伪造 60 FPS，0 帧时除零；`bench` 未锁定键鼠输入；`--speed unlimited` 调速键与 `[`/`]` 边界处理异常；鼠标拖拽进度条/浮层串扰 3D 视角。 | 启动前初始化 `live.factor`；暂停时去重/停发 `Input`；关窗置 `live.stop=true` 并立即退出；仅实际渲染帧计入 `Monitor`；`bench` 禁用交互键；修复调速、高度键与视角拖拽判定。 |
| **M-14** | `src/ui.cpp:53-82, 352-377` `src/gpu.cpp:290-296, 411-432` | `glGetString()` 返回 `nullptr` 存在 UB；`graphics()` 抛异常时对未初始化的 `scene/context` 调用 free；未显式声明 GL 版本与 Profile，且 ImGui 用 `#version 130` 与主着色器 `330 core` 冲突；320 条半透明光幕线开启 `glDepthMask(GL_TRUE)` 导致遮挡错误；每次重置/换车道销毁重建整个窗口、GL 上下文和 130 万网格。 | 保护空指针与初始化状态；统一 GL 3.3 配置与加载器；半透明线关闭深度写入；跨局复用窗口与上下文。 |
| **M-15** | `src/ui.cpp:226-250, 365, 374` `src/pad.cpp:9-31` | 窗口失焦时手柄仍可操控机器人与触发重启；`demo --input gamepad` 演示期忽略手柄，键盘接管后才打开手柄并在无设备时崩溃；`Pad(false)` 仍调用 `SDL_PumpEvents()` 且从未清空事件队列。 | 手柄输入受窗口焦点门控；`demo` 拒绝或提前初始化手柄；`!device` 时直接返回并定期排空事件队列。 |
| **M-16** | `src/graphics.cpp:54` `src/ui.cpp:92-103, 299-308` `tools/display_memory.py:50, 79` | `/proc/self/maps` 字符串截取易受 `(deleted)`/挂载路径影响；`display.csv` 漏记末帧且混入落盘期静止帧；`display_memory.py` 强制 GPU 0 且遇到 WSL2 `nvidia-smi` 输出 `[N/A]` 直接抛错中断 10 分钟测试，样本不足 40 行时前后均值区间重叠。 | 用 `dl_iterate_phdr` 校验加载库；模拟结束即停止 `Monitor` 并补写末帧；对 `nvidia-smi [N/A]` 优雅降级并校验样本量。 |
| **M-17** | `CMakeLists.txt:14-15, 57` `tools/deps.sh:7-15` `restore.sh:4, 23, 26-28` | `JOB_POOLS compile=5` 强行覆盖 `TB_COMPILE_JOBS`；`TB_BUILD` 恒拼入 `CMAKE_CXX_FLAGS_RELEASE`；`deps.sh` 缺 `--proto =https` 与超时、先 `mv` 后校验（坏包卡死缓存）且每次重解压触发重编；`restore.sh` `cd` 后打印相对路径 `../logs/...` 误导用户，且 `apt-get install` 无 `-y` 阻塞非交互运行。 | 参数化并发池与按当前配置展开 `TB_BUILD`；`deps.sh` 校验后再 `mv` 并按标记跳过解压；`restore.sh` 打印绝对/根相对日志路径。 |
| **M-18** | `tools/v21.py:61, 89-93` `tools/{roads,check_hardware,hardware_study,generalization,drive_probe,tilt_study,wheel_contact}.py` | `v21.py` 多线程失败捕获未加锁存在 `copytree` 竞态且子进程输出直接交错打屏；各脚本 `--out` 校验口径不统一（多处依赖 CWD 或用 `is_relative_to` 放行 `--out run` 本身，部分缺提前存在性检查）；`acceptance.sh`/`benchmarks.sh`/`drive_*.py` 在 D250 切换后静默变更为 D250 且未涵盖 `mpc21`。 | 失败捕获加 `threading.Lock` 并重定向子进程日志；抽象公共 `fresh_run_dir()` 校验；给批测脚本显式提供 `--hardware` 与 `mpc21` 选项。 |
| **M-19** | `tools/video.sh:20` `tests/{hardware,drive_input,input,rebuild}.sh` `tools/v{1,2}_report.py` | `video.sh` 未开 `nullglob`（0 帧时误判 `n=1`）；多份测试脚本缺 `-o pipefail` 及 `xdotool` 检查；`v1_report.py`/`v2_report.py` 用 `assert` 做数据校验（`-O` 下失效）且 `v2_report.py` 硬编码 CSV 列下标。 | 补齐 `pipefail`/`nullglob`/依赖检查，数据校验改显式异常并按表头名读列。 |
| **M-20** | `docs/Restore.md:120` `TrayBot-C/README.md` `Runtime.md:107` `docs/{V21,Roads,Validation}.md` `PROMPT.md:10` | `Restore.md:120` 仅跑 5/9 份 Python 测试且 10 份 Python 测试均未接入统一测试入口；文档混用 `python` / `python3` / `/usr/bin/python3`；`Runtime.md:107`（“禁用 6 N·m 峰值”）、`V21.md:45`、`Roads.md:62`、`PROMPT.md:10`（6 项离线测试）、`Validation.md:246` 存在切默认 D250 后的过时描述；`README.md` 与 `Validation.md` 共含 **77 处**指向未跟踪 `run/` 的链接，在 GitHub/新克隆下全部 404。 | 统一使用 `python3` 并覆盖全部 `tests/*.py`；同步文档中的扭矩上限、测试总数与默认底盘说明；对依赖离线证据包的链接做统一标注。 |
| **M-21** | 工作区根 `TrayBot-RevC.zip`、`TrayBot-Design.md:54-55` | 根目录遗留未跟踪的 815 KB 初始压缩包 `TrayBot-RevC.zip`；`TrayBot-Design.md:54-55` 示例命令输出至 `--out review`/`review780`，违背 `AGENTS.md` 写入 `run/` 的约定且未被 `.gitignore` 忽略。 | 清理本地遗留压缩包，将 `TrayBot-Design.md` 示例路径改为 `run/review*`。 |

---

## 5. Low（低优先级）与代码可维护性建议

1. **巨型函数与跨文件重复魔数**：`src/control.cpp`（`Classical` 含 35+ 状态成员与 6 个版本开关，`wheels()` 超 100 行多层补丁叠加）与 `src/mpc.cpp`（`Planner::predict()` 185 行）之间手写复制了十余个共享常数（`0.120, 0.20, 0.055, 0.25, 6., 1.3, 0.41, 0.85, 0.75, 0.11, 1.75, 1.7` 及 `10000`）；`Classical::wheels` 在 `o.now_us < lateralUntil` 分支覆盖了前文刚算完的 `reserve`/`d`。建议将共享常数收敛到单一结构并拆分函数。
2. **`dashboard.cpp` 残留原车常数与细节**：`src/dashboard.cpp:423` 仍用 `double reserve = 4;` 初始化（对比 `eval.hpp` 已改为各轴额定值）；`outcome` 徽章仅区分 `rim`/`off_map` 未区分 `tilt`/`fallen`/`reset`；粗体字体未合并 CJK；F1 帮助面板遗漏 `1-6`、`Z`、`F12`、`Tab`/`Shift+Tab`、`LB`/`RB`/`A`。
3. **Shader 与渲染细节**：`src/gpu.cpp:27` 顶点法线变换 `mat3(model)*normal` 未用逆转置矩阵；`rect.width/height <= 0` 未防除零；`arena` 判定硬编码 `surfaces == 4`；`scene.cpp` 在 arena 高低摩擦箱体区域画地面轨迹缺少 `+0.002` 偏移产生 Z-fighting；`gpu.cpp` 每帧重复调用 6 次 `glGetUniformLocation` 且阴影贴图未设 `GL_CLAMP_TO_EDGE`。
4. **物理步进冗余计算**：`src/experiment.cpp:389, 412` 每物理步 `mj_step` 后都再调一次完整 `mj_forward`，在非 IMU/非终步子步（如 `dt=0.5 ms` 的奇数步）存在可观的重复约束求解开销。
5. **边界与健壮性微项**：`SupportObserver` 隐式要求 IMU 零延迟且未检几何分母；`curtain.cpp:35` 光束宽度上限 `int(2 * p.radius / p.pitch)` 建议加 `1e-9` 防浮点下截断；`Environment` 的 `queue[64]` 建议在 `reset()` 校验与 `ir` 频率及延迟上限的关系；`sweep()` 用 `h.dump()` 导致 `830` 与 `830.0` 目录命名不一致；`M2` 用 `int(offset*1000)` 建议改 `std::lround`；`Recorder::consume()` 结束时未像 `budget`/`sat` 那样关闭 `unload_mask`/`recovery_mask`；`include/tb/mpc.hpp:solverName()` 缺越界保护；`include/tb/session.hpp` 存在未使用字段 `drawn`/`fps`/`time`。
6. **输入与测试细节**：`ui.cpp` 未绑定小键盘 `+`/`-`；非 `arena` 下手柄 `A` 键无法重置；`mapDevice()` 在死区内会输出 `-0.0`；`tests/pad.cpp` 断言失败可能泄漏虚拟手柄与 SDL 子系统。
7. **CMake 与仓库卫生**：全局 `-Wall -Wextra -Wpedantic` 污染第三方 `tb_widgets`；缺少 SDL2 时静默跳过无提示；`tests/stand.cpp` 每次编译但未进 CTest，`clock_step` 未自动化验证；`CMakeLists.txt` 缺少 ASan/UBSan 构建选项；`.gitattributes` 可补充 `*.bin *.zip *.mp4 *.gz *.zst binary`。

---

## 6. 建议整改路线图

### 第一阶段（P0：立即修复，消除崩溃、数据污染与测试破坏）
1. **解除 `Assembly.Golden` 对 `run/h780` 的耦合**（`tests/sim.cpp`），并更新 `TrayBot-C/README.md` 校核说明（C-1）。
2. **修复 `Environment::deliver()` 的 `dt` 相关性及 `sample()` 触发 `End::Numeric` 丢失记录问题**（`src/experiment.cpp`、`src/record.cpp`）（C-2）。
3. **封堵 `replay --verify` 缺口**：补录 `live->stop`、`mpc.csv` 去 `\r` 与时间戳核对、强制关键哈希校验（`src/run.cpp`、`src/batch.cpp`、`src/mpc.cpp`）（C-3）。
4. **修复 `dashboard.cpp` 字体空指针崩溃**并增加回退默认字体（C-4）。
5. **修复 `tools/road_report.py:present()` 遗漏 `--hardware base`**、`tools/archive.sh` 路径错位、`tools/display-test.sh` 的 `python3` 调用（H-15）。
6. **修复 `Recorder` 饱和事件、`Evaluation::minReserve` 负余量、`solveLqr` 死循环防护、`QP::solve` 回溯退出与 `dladdr` 空指针检查**（H-3、H-4、H-7、H-9）。

### 第二阶段（P1：工程加固与 D250 适配）
1. **修复 `CMakeLists.txt` 的 `$ORIGIN`-相对 `BUILD_RPATH`**、`JOB_POOLS` 与 `TB_BUILD` 宏；补强 `tools/deps.sh` 与 `restore.sh`（H-14、M-17）。
2. **补齐测试盲区**：在 `tests/alloc.cpp` 补全 `calloc`/`realloc`/C++17 对齐 `new` 钩子；在 CTest 新增 **D250 闭环仿真**、**D250 零分配**、**`replay` 篡改拒收**、**`dt=0.5 ms` 闭环对照**与 **Python 统一回归入口**（H-14）。
3. **修复物理与仿真边界**：增加 MuJoCo `d->warning` 监测、固定 XML/CSV 的 `std::locale::classic()`、限制高度场最大网格数、修复 `freshDirectory()` 与 `check_design.py` 对 `results/` 的只读保护（H-6、H-8、H-9）。
4. **修复 GUI 稳定性**：解决 `Session::commands` 启动/收尾溢出、HiDPI 缩放错位、回放拖动卡顿/清历史、GL/ImGui 异常泄漏、手柄热插拔重连及 WSL Mesa 空环境变量/版本硬编码问题（H-10、H-11、H-12、H-13）。

### 第三阶段（P2：控制模型精化与架构清理）
1. **物理动力学与底盘参数化升级**（影响既有数值基线，需按 `AGENTS.md` 单变量对照验证并留存新基线）：
   - 修正旋转系滚球 `12/7`、`5/7` 动力学系数（H-1）并补单测；
   - 将轮端负载补偿、冲击扭矩分配及 MPC 偏航模型按底盘 `p.wheel.limit`/`p.r`/惯量参数化（H-2）；
   - 域分离 M4 `perturb()` 与光幕 `rng` 随机流（H-5）；
   - 修正 `Attitude::update` 偏航欧拉积分与无保护 `tan(pitch)`、`trajectory` 负速与 `BallFilter::ingest` 无效帧边界（M-2、M-3、M-4）。
2. **文档与代码维护性收尾**：统一文档中 `python3`、测试总数、D250 扭矩口径及未跟踪 `run/` 链接说明（M-20）；抽离 `control.cpp` 与 `mpc.cpp` 的共享控制常数（Low #1）。

### 整改后建议复测命令（在 `TrayBot-C/` 执行）
```bash
# 1. 机械与接口校核
python3 -m unittest -v test_design
PYTHONPATH=tools python3 -m unittest discover -v -s tests -p '*.py'
g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/review-smoke && ./run/review-smoke

# 2. 无窗口与桌面版构建及全量 CTest
cmake --build build --parallel && ctest --test-dir build --parallel 4 --output-on-failure
cmake --build build-ui --parallel && ctest --test-dir build-ui --parallel 4 --output-on-failure

# 3. 涉及控制/物理/建模改动时，按受影响阶段补跑 M3/M4、dt=0.5 ms 与 replay --verify
./build/traybot test --stage M3 --headless --controller mpc21 --compare --out run/review-m3
./build/traybot replay --run run/review-m3/nominal/closed_loop --verify --out run/review-verify
```
