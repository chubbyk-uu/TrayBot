# TrayBot

[简体中文](README.md) | English

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![Release](https://img.shields.io/badge/Release-v3.0.0-informational.svg)](https://github.com/chubbyk-uu/TrayBot/releases/tag/v3.0.0)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C.svg)
![MuJoCo 4.2.0](https://img.shields.io/badge/MuJoCo-4.2.0-orange.svg)
![Platform](https://img.shields.io/badge/Platform-Ubuntu%2024.04%20%7C%20WSL2-772953.svg)

A two-wheeled self-balancing robot carrying a two-axis gimbal tray with a free-rolling ball on top. The chassis must pitch forward to accelerate, turning pushes the ball outward, and aggressive tray motion kicks the body off balance. **How do you make it responsive to drive, keep the robot upright, and stop the ball from hitting the rim?**

TrayBot is a native C++20 / MuJoCo 4.2.0 simulation and control benchmark for this coupled problem. Controllers rely strictly on causal onboard sensors and a dual-axis infrared light curtain—with zero ground-truth leakage. Under the exact same vehicle dynamics and actuator limits, we compare classical feedback, Model Predictive Control (MPC), imitation learning, and pure reinforcement learning (PPO / SAC) across automated road tests and real-time keyboard/gamepad driving.

[Which Controller to Try](#which-controller-to-try) · [Install & Drive](#install--drive) · [Version History](#version-history) · [D250 Milestone](TrayBot-C/docs/D250-Milestone.md) · [Public Road Benchmark](TrayBot-C/Roadmap.md) · [Docs Index](TrayBot-C/docs/README.md)

[![Side-by-side at the same timestamp: V2.2 MPC (left) vs Hierarchical SAC (right) crossing alternating single-wheel steps.](TrayBot-C/docs/d250-drive.jpg)](https://github.com/chubbyk-uu/TrayBot/releases/download/v3.0.0/TrayBot-D250-MPC-vs-SAC.mp4)

[Watch 38 s side-by-side video](https://github.com/chubbyk-uu/TrayBot/releases/download/v3.0.0/TrayBot-D250-MPC-vs-SAC.mp4) · [Download v3.0.0 weights & per-case data](https://github.com/chubbyk-uu/TrayBot/releases/tag/v3.0.0) · [Reproduce all 4 demo clips](TrayBot-C/reference/d250-demo/README.md)

## Key Highlights & Vehicle Specs

- **Two-way dynamics & strict causal sensing**: Full chassis–tray dynamic coupling with no hidden supports, external stabilization, or ground-truth leakage. The ball is measured by a dual-axis 160-beam IR light curtain (200 Hz, 5 ms latency), paired with 500 Hz IMU and encoder readings.
- **Same-plant benchmark & deterministic replay**: Every controller runs under the same 1 kHz physics and continuous torque limits, verified at both 1 ms and 0.5 ms physics timesteps, with deterministic `replay --verify`.
- **Standalone C++20 runtime**: Both headless evaluation and the GPU-accelerated desktop app (keyboard, gamepad, live plots) run without Python, ROS 2, or ML frameworks; `sac-drive` runs native C++ inference directly from archived weights.
- **Default vehicle (D250)**: 250 mm wheel diameter, 100 mm ground clearance, 8 N·m continuous per wheel; 400 × 400 mm clear tray with a 50 mm free-rolling ball (0.1 kg); 2-axis gimbal (`pitch_y`, `roll_x`) capped at 4 N·m per axis (±25° target range, ±30° mechanical stops). See the [mechanism animation](TrayBot-C/TrayBot-Axes.gif) and [design spec](TrayBot-C/TrayBot-Design.md).

## Which Controller to Try

Start with **V2.2 MPC** if you want the tightest ball-centering and steering precision. Switch to **Hierarchical SAC** if you want continuous steering over alternating cross-slopes and single-wheel steps. Both controllers ship ready to drive—no training required.

| D250 Driving Arena, 1 ms simulation | V2.2 MPC | Hierarchical SAC |
|---|---:|---:|
| CLI name | `mpc22-448` | `sac-drive` |
| Completed full run | 756/800 | **773/800** |
| Cross-slope lane-change subset completed | 47/72 | **69/72** |
| Completed & max ball offset ≤ 100 mm | 731/800 | **734/800** |
| Mean ball-offset RMS on 742 common runs | **7.05 mm** | 9.63 mm |

SAC's main advantage is on cross-slope transitions. Across the 742 runs completed by both controllers, SAC tracks forward/reverse speed commands more tightly, while MPC tracks yaw more accurately and keeps the ball closer to center. The [D250 milestone report](TrayBot-C/docs/D250-Milestone.md) breaks down rim hits, body tilt faults, ball velocity, and 0.5 ms half-step cross-checks; run `python3 tools/d250_summary.py` inside `TrayBot-C/` to audit the archived per-case tables offline.

**Simulation results only—hardware has not yet been tested.** Recorded gamepad traces come from human teleoperation in simulation; replaying identical stick inputs can steer two controllers onto different slope edges. The 800-case driving arena and the [352-case public road suite](TrayBot-C/Roadmap.md#各版本在同一批道路上跑得怎样) are scored separately (the public road MPC baseline uses V2.1).

## Install & Drive

### Prerequisites & Build

- **OS**: Ubuntu 24.04 x86_64, or Windows WSL2 with Ubuntu 24.04 (GCC 13, CMake 3.22+, Ninja).
- **Graphics**: Hardware OpenGL acceleration is required for the desktop GUI; headless simulation, testing, and offline score verification require neither a GPU nor Python.

With Git installed, run the commands below. `restore.sh` verifies baseline checksums, installs system packages via `sudo apt-get`, fetches MuJoCo 4.2.0, builds the targets, and runs CTest.

~~~bash
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot

# Full build (headless + desktop GUI, recommended for interactive driving)
bash restore.sh --apt --gui

# Headless-only build (for servers without a GPU or CLI-only benchmarks):
# bash restore.sh --apt

cd TrayBot-C
~~~

### Drive It Yourself

Run either command inside `TrayBot-C/`. Close the window and launch the other to compare both controllers from the exact same spawn point, input mode, and drive profile.

~~~bash
./build-ui/traybot drive --hardware d250 --controller mpc22-448 --terrain arena --input keyboard
./build-ui/traybot drive --hardware d250 --controller sac-drive --terrain arena --input keyboard
~~~

- **Keyboard**: `W` / `S` forward and reverse, `A` / `D` steer, `Tab` / `Shift + Tab` switch lanes, `R` reset.
- **Gamepad**: Replace `keyboard` with `gamepad`. Left stick drives, right stick orbits camera, `LB` / `RB` switch lanes. Defaults to Standard profile; append `--drive-profile sport` for Sport mode.
- **Camera & stepping**: Press `5` for a close-up tray view, `Space` to pause, `.` to single-step, `F1` for key bindings, `Esc` to quit. See the [Driving Guide](TrayBot-C/docs/Driving.md) for ROS 2 keyboard bridging, recording, and gamepad setup.

### Automated Demos & Offline Verification

The first command opens an automated hill-climbing demo in the GUI, the second runs a headless 12° mixed-road test, and the third reproduces the archived D250 summary table directly from repo data (no GPU or re-simulation needed).

~~~bash
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8
./build/traybot road --headless --controller mpc21 --terrain route --grade-deg 12 \
  --relief-mm 20 --length-m 6 --target-mps 1.2
python3 tools/d250_summary.py
~~~

Omitting `--controller` defaults to V1; `mpc22-448` and `sac-drive` target interactive `drive`, while automated road tests use `mpc21`. Inspect `metrics.json` in the output directory after any run, or follow the [Testing & Replay Guide](TrayBot-C/docs/Testing.md) to replay it deterministically.

## Version History

| Version | Approach | Outcome |
|---|---|---|
| [V1](TrayBot-C/docs/Validation.md) | Classical feedback for chassis & tray | Stable standalone balance; baseline reference for later iterations |
| [V2](TrayBot-C/docs/MPC.md) | 40-step horizon MPC | Reduced regular-road ball-offset RMS from 5.25 to 4.36 mm |
| [V2.1](TrayBot-C/docs/V21.md) | Tray IMU fusion + impact recovery | Reduced regular-road RMS to 2.71 mm; kept as public road baseline |
| [V2.2](TrayBot-C/docs/V22-WorldRoll.md) | World-frame tray roll stabilization | `mpc22-448` for daily driving; [FAST](TrayBot-C/docs/V22-Fast.md) for snappier start/stop |
| [V3-D](TrayBot-C/docs/V3-D.md) | Residual PPO torque on top of MPC | Intervenes only when needed; public challenge passes up from 119 to 137 |
| [V4](TrayBot-C/docs/V4-E6.md) · [V4.1](TrayBot-C/docs/V41-Dual.md) | Imitation learning (DAgger) vs PPO fine-tuning | DAgger passed 138/156 challenge cases; gamepad testing exposed idle jitter |
| [V5](TrayBot-C/docs/V5.md) | RL-modulated MPC targets | 6 models matched V2.1 at 69/96 dev cases |
| [V6](TrayBot-C/docs/V6.md) · [V6.1](TrayBot-C/docs/V61.md) | Neural outer loop replacing online MPC | Eliminated online QP solve; V6.1 passed 134/156 public challenge cases |
| [V7](TrayBot-C/docs/V7-7.md) · [V7.5](TrayBot-C/docs/V75-Summary.md) | Pure PPO from scratch | Switching to world-frame gimbal targets markedly improved flat & high-speed turns |
| [V7.6](TrayBot-C/docs/V76-Accept.md) | Decoupled chassis/tray + parking branch | Long-duration parking across all 18 configs; steady-state speed bias on slopes |
| [V8](TrayBot-C/docs/V8-Chassis.md) | Same-curriculum, same-budget PPO vs SAC | SAC tracked uphill better, PPO downhill; led to dedicated slope-park & drive studies |
| [RL-1 Chassis](TrayBot-C/docs/RL1-Chassis.md) · [RL-2R3 Tray](TrayBot-C/docs/RL2-Tray.md) | Pure SAC for continuous driving + predictive ball braking | Earlier ball braking on cross-slope reversals; shipped as `sac-drive` |

See the [Roadmap](TrayBot-C/Roadmap.md) for full public benchmark tables and paired blind tests, and the [Experiment Archive](TrayBot-C/docs/archive/README.md) for intermediate checkpoints, rejected approaches, and failure postmortems. Blind-test routes differ across rounds and are compared only within the same batch.

## Repository Layout

~~~text
TrayBot/
├── restore.sh                  # One-step setup: deps, MuJoCo 4.2.0, build & CTest
├── LICENSE                     # GNU GPL v3.0 license text
└── TrayBot-C/
    ├── include/tb/ & src/      # Standalone C++20 control core, MuJoCo sim, eval/replay & GUI
    ├── rl/                     # PPO / SAC / imitation training scripts & pybind11 samplers
    ├── reference/              # Frozen weights, benchmark manifests, score tables & demo inputs
    ├── tools/ & tests/         # Batch runners, offline audit (d250_summary.py), plots & tests
    └── docs/                   # Milestone reports, driving/testing/training guides & archives
~~~

## Documentation & Evidence

> Note: Detailed technical docs under `TrayBot-C/docs/` are currently written in Chinese, while source code, CLI flags, and archived data tables (`scores.tsv.gz`, `metrics.json`) use English identifiers.

- **Design & Runtime**: [Mechanism Animation](TrayBot-C/TrayBot-Axes.gif) · [Mechanical Design](TrayBot-C/TrayBot-Design.md) · [Sensors & Timing](TrayBot-C/Runtime.md)
- **Engineering & Reproducibility**: [Engineering Handbook](TrayBot-C/README.md) · [Restore & Migration](TrayBot-C/docs/Restore.md) · [Training & Audit](TrayBot-C/docs/Training.md)
- **Status & Archives**: [Current Status](TrayBot-C/STATUS.md) · [Docs Index](TrayBot-C/docs/README.md) · [Handoff History](TrayBot-C/docs/archive/status/README.md)

To browse early V1/V2 videos and plots without building, download the [offline evidence bundle](https://github.com/chubbyk-uu/TrayBot/releases/download/v2.0.0/TrayBot-V1-V2-Final-Evidence.zip) (~508 MiB), extract it, and open `打开报告.html`.

## License

This project is licensed under the **GNU General Public License v3.0 (GPL-3.0)** — see the [LICENSE](LICENSE) file for the full text.

Third-party dependencies fetched during setup or linked from the system (including MuJoCo, Eigen, nlohmann/json, Dear ImGui, ImPlot, GLFW, SDL2, and GoogleTest) remain subject to their respective open-source licenses.
