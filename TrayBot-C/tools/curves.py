"""离线绘图。只读实测 CSV，路径传入单局或包含多局的目录。"""

import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from traces import open_trace

plt.rcParams.update(
    {
        "font.size": 9,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.alpha": 0.18,
        "legend.frameon": False,
        "lines.linewidth": 1.25,
        "axes.prop_cycle": plt.cycler(color=["#037a82", "#de681f", "#4759aa", "#bc4372"]),
    }
)


def plot(file):
    root = file.parent
    meta = json.loads((root / "manifest.json").read_text())
    info = meta["trial"]
    stage = info["stage"]
    keys = (
        "t_us end_us pitch forward tau_L tau_R"
        if stage == "M1"
        else "t_us end_us pitch forward tau_L tau_R tau_P tau_T ball_x ball_y est_x est_y abs_pitch abs_roll ref_v yaw ref_yaw"
    ).split()
    with open_trace(file) as stream:
        columns = stream.readline().decode().strip().split(",")
        data = np.loadtxt(stream, delimiter=",", usecols=[columns.index(c) for c in keys], ndmin=2)
    if not data.size:
        return
    a = dict(zip(keys, data.T))
    start = a["t_us"] * 1e-6
    t = a["end_us"] * 1e-6
    if stage == "M1":
        fig, axes = plt.subplots(3, 2, figsize=(11, 6), constrained_layout=True)
        for col, mask in enumerate([t >= 0, t > 8]):
            for row, (ys, label) in enumerate(
                [
                    ([("pitch", "body")], "Pitch (deg)"),
                    ([("forward", "axle")], "Speed (m/s)"),
                    ([("tau_L", "left"), ("tau_R", "right")], "Wheel torque (Nm)"),
                ]
            ):
                ax = axes[row, col]
                for j, (key, name) in enumerate(ys):
                    ax.plot(
                        (start if key.startswith("tau") else t)[mask],
                        a[key][mask] * (180 / np.pi if key == "pitch" else 1),
                        label=name,
                        ls="--" if j else "-",
                    )
                ax.set_ylabel(label)
                if row == 2:
                    ax.legend()
                    ax.set_xlabel("Simulation time (s)")
            axes[0, col].set_title(["Release", "Final two seconds"][col])
        fig.suptitle(
            f"TrayBot   /   M1   /   {info['tilt_deg']:+.0f}° release   /   fixed tray and payload"
        )
    else:
        fig, axs = plt.subplots(4, 1, figsize=(11, 8), sharex=True, constrained_layout=True)
        for ax, (keys, unit, k) in zip(
            axs,
            [
                (["ball_x", "ball_y", "est_x", "est_y"], "Ball (mm)", 1000),
                (["pitch", "abs_pitch", "abs_roll"], "Angle (deg)", 180 / np.pi),
                (["forward", "ref_v", "yaw", "ref_yaw"], "m/s or rad/s", 1),
                (["tau_L", "tau_R", "tau_P", "tau_T"], "Torque (Nm)", 1),
            ],
        ):
            for key in keys:
                ax.plot(
                    start if key.startswith(("ref", "est", "tau")) else t,
                    a[key] * k,
                    label=key,
                    ls="--" if key.startswith(("ref", "est")) else "-",
                )
            ax.legend(ncol=4, loc="upper right")
            ax.set_ylabel(unit)
        axs[-1].set_xlabel("Simulation time (s)")
        fig.suptitle(
            f"TrayBot   /   {stage}   /   {info['mode']}   /   {meta['derived']['H_mm']:.0f} mm   /   seed {info['seed']}"
        )
    fig.savefig(root / "curves.png", dpi=135)
    plt.close(fig)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor

    files = sorted(
        {
            f.parent / "telemetry.csv"
            for folder in sys.argv[1:]
            for f in Path(folder).rglob("telemetry.csv*")
            if f.name in ("telemetry.csv", "telemetry.csv.gz")
        }
    )
    if not files:
        raise SystemExit("请传入包含 telemetry.csv 的实验目录")
    with ProcessPoolExecutor(max_workers=min(len(files), 4)) as pool:
        for _ in pool.map(plot, files):
            pass
    print(f"生成 {len(files)} 组轨迹图")
