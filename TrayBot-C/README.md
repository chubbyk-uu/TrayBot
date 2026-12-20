# TrayBot TB–01 · Rev C

**解压后在 TrayBot-C 目录打开本地 Codex，发送下面这一段即可。**

> 读取 PROMPT.md 并按它直接开发 V1。先复跑离线校核，尽快在默认高度用 C++20 和 MuJoCo 做出真实双轮站立，再完成红外稳球、整车行驶、测试和交互演示。持续推进并留下可复现证据。MPC 和强化学习只留接口。

本包是开发交接材料。可以立即运行离线机械校核和 C++ 接口自测。仿真程序、渲染与闭环实验由本地 Codex 实现。若已有旧工程，先比对再合并，保留用户代码与历史结果。

| 阅读顺序 | 需要知道的内容 |
|---|---|
| 1 · [PROMPT.md](PROMPT.md) | 本地 Codex 执行任务，含优先级和验收要求 |
| 2 · [TrayBot-Design.md](TrayBot-Design.md) | 机械装配、动力学、红外光幕、控制律、M0～M5 验收 |
| 3 · [Runtime.md](Runtime.md) | 构建、线程、时序、接口、性能测量和命令行 |
| 4 · [Roadmap.md](Roadmap.md) | V1 只落实第 1 节。其余为 MPC、强化学习及组合实验 |
| [reference/control.hpp](reference/control.hpp) · [reference/smoke.cpp](reference/smoke.cpp) | 可独立编译的 C++20 接口样例和测试，不含控制律 |
| [traybot.json](traybot.json) · [boxes_mm.json](boxes_mm.json) | 参数源，机械图纸和配置保留 TB01-B 版本号 |
| [layout.png](layout.png) · [gimbal.png](gimbal.png) · [TrayBot-Axes.gif](TrayBot-Axes.gif) | 总图、云台图与非比例运动示意，另附 SVG |
| [geometry.py](geometry.py) · [check_design.py](check_design.py) · [test_design.py](test_design.py) | 离线校核和 6 项回归测试 |
| [results/summary.csv](results/summary.csv) · [results/detail.json](results/detail.json) | 十组基线、惯量、K、构件位置和预算。逐对间隙与测试记录也在 results 下 |

## 随包可执行的两项检查

在 Linux 或 WSL2 的项目根目录执行。第一项只需 C++20 编译器，第二项建议使用 Python 3.12 的独立虚拟环境。均不需要 MuJoCo。

~~~bash
mkdir -p run
g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/interface-test
./run/interface-test

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-check.txt
python -m unittest -v test_design
python check_design.py --all --out run/preflight
python check_design.py --height-mm 780 --mode linear_density --out run/h780
~~~

已有基线由 Python 3.12、NumPy 2.3.5、SciPy 1.17.0 生成。不同数值库允许浮点容差，发现差异先查原因。不得覆盖 results。默认盘面高 830 mm，可改 traybot.json 的 tray_height_mm。高度区间为 630～1030 mm，切换高度后重建模型。fixed_mass 保持总质量 15 kg，linear_density 按立柱长度变质量。

## 如何判断进展

先看本地 Codex 生成的 STATUS.md 和首个 10 s 双轮站立记录。全车达标看 M3 的 16 s 自动行驶结果，须同时满足车速、偏航和稳球门槛。M4 再看 20 局扰动成绩。仿真通过也不能代替实物电机、结构与热设计验证。
