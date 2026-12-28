# D250 同场演示

[视频](https://github.com/chubbyk-uu/TrayBot/releases/download/v3.0.0/TrayBot-D250-MPC-vs-SAC.mp4)左边是 V2.2 MPC，右边是分层 SAC。两车各自在仿真里独立跑完，同步回放。两者输入相同，实际速度、位置和过障时刻可能不同。

车辆为 830 mm、固定质量的 D250，运动档，物理步长 1 ms。四段指令取自[驾驶场清单](../drive-suite/plan.jsonl.gz)。原生命令行限制种子范围，演示取原种子除以 10007 的余数，路宽沿用命令行默认值。演示单独计数，不替换[800 场原始成绩](../../docs/D250-Milestone.md)。

| 输入目录 | 画面与动作 | 种子 | 片中仿真时间 | 相机与回放速度 |
|---|---|---:|---|---|
| `scene0` | 急转、反打、松杆制动 | 7118 | 21～30 s | 1，原速 |
| `scene1` | 左右单轮交替上 10 mm 台阶 | 7711 | 3.75～4.75 s，再看 3.5～6.5 s | 6，三分之一速。再用 1，半速 |
| `scene2` | 横坡左右连续换边 | 7756 | 3.5～6.5 s | 3，半速 |
| `scene3` | 穿越驾驶场横坡的坡肩 | 7123 | 1～9 s | 1，原速 |

视频的球峰从各片段起点累计。[结果表](results.tsv)统计每一整局，含回放文件的 SHA-256。球距为球心到盘心的平面距离，球速为球心相对托盘的平面速率。两者均从每 1 ms 记录的仿真真值计算，供演示和复核使用。

## 重新跑一遍

按[项目首页](../../../README.md)构建，在 `TrayBot-C/` 下用 Bash 运行。每局结束后都会用原输入重新积分，复核结果见各自的 `-check/replay.json`。

~~~bash
mkdir -p run
out=$(mktemp -d run/video-XXXXXXXX)
printf '%s\n' "$out"
for n in 0 1 2 3; do
  src=reference/d250-demo/scene$n
  read -r -a args < "$src/args.txt"
  for car in mpc22-448 sac-drive; do
    ./build/traybot drive --controller "$car" "${args[@]}" --inputs "$src" --out "$out/$n-$car"
    ./build/traybot replay --run "$out/$n-$car" --verify --out "$out/$n-$car-check"
  done
done
~~~

想看桌面回放，可接着运行 `./build-ui/traybot replay --run "$out/1-sac-drive" --camera 1 --out "$out/view"`。把 `1-sac-drive` 换为 `1-mpc22-448` 查看同一指令下的 MPC，并为新回放指定另一个输出目录。
