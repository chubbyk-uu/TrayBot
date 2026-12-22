"""重放手柄首分钟，比较两种控制器的低频摆动。运行目录须为 TrayBot-C。"""

import argparse
import csv
import json
from pathlib import Path
import subprocess

import numpy as np

SOURCE = Path("reference/drive-dagger/inputs.csv")
SIGNALS = ["q_pitch", "q_roll", "ball_x", "ball_y", "abs_pitch", "abs_roll", "rate_P", "rate_T"]


def load(folder):
    with (folder / "telemetry.csv").open() as f:
        names = f.readline().strip().split(",")
        return np.loadtxt(f, delimiter=",", usecols=[names.index(c) for c in SIGNALS], max_rows=60000)


def analyze(folder, name):
    metrics = json.loads((folder / "metrics.json").read_text())
    x = load(folder)
    dist = 1000 * np.linalg.norm(x[:, 2:4], axis=1)
    exceed = np.flatnonzero(dist > 100)
    record = dict(
        case=name,
        end=metrics["end"],
        seconds=metrics["duration_s"],
        peak_mm=metrics["ball_peak_mm"],
        rms_mm=metrics["ball_rms_mm"],
        first100_s=exceed[0] / 1000 if len(exceed) else None,
    )
    for s in (16, 32):
        y = x[s * 1000 : (s + 7) * 1000, :2]
        for j, axis in enumerate(("pitch", "roll")):
            pp = freq = None
            if len(y) == 7000:
                pp = np.rad2deg(np.ptp(y[:, j]))
                amplitude = abs(np.fft.rfft(np.hanning(len(y)) * (y[:, j] - y[:, j].mean())))
                freq = (amplitude[3:36].argmax() + 3) / 7
            record[f"{axis}{s}_pp_deg"] = pp
            record[f"{axis}{s}_hz"] = freq
    return record, x


def plot(series, out):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False})
    fig, axes = plt.subplots(3, 1, figsize=(12, 7.3), sharex=True, layout="constrained")
    fig.suptitle("D250   /   同一段手柄实录，1 ms 步长", x=0.06, ha="left", fontsize=17, weight="bold")
    for name, label, color in [("dagger", "V4 DAgger", "#c34230"), ("mpc21", "V2.1", "#097f86")]:
        x = series[name]
        t = np.arange(len(x)) / 1000
        for ax, y in zip(
            axes,
            [np.rad2deg(x[:, 0]), np.rad2deg(x[:, 1]), np.linalg.norm(x[:, 2:4], axis=1) * 1000],
            strict=True,
        ):
            ax.plot(t[::4], y[::4], color=color, lw=1.4, label=label)
    for ax, unit in zip(axes, ["云台俯仰 (°)", "云台横滚 (°)", "球距 (mm)"], strict=True):
        ax.grid(color="#d9e1e5", lw=0.6)
        ax.set_xlim(0, 60)
        ax.set_ylabel(unit, fontsize=12)
        ax.spines[["top", "right"]].set_visible(False)
        ax.axvspan(32, 39, color="#f4dfbd", alpha=0.42, zorder=-1)
    axes[0].legend(loc="upper right", ncol=2, frameon=False)
    axes[-1].axhline(100, color="#695952", ls="--", lw=1)
    axes[-1].set_xlabel("仿真时间 (s)")
    fig.savefig(out, dpi=140)
    plt.close(fig)


def main(out):
    out.mkdir()
    rows, series = [], {}
    for case in ("arena", "flat", "forward", "yaw"):
        src = SOURCE.parent
        if case in ("forward", "yaw"):
            src = out / (case + "-input")
            src.mkdir()
            with SOURCE.open() as f, (src / "inputs.csv").open("w") as dest:
                reader = csv.DictReader(f)
                writer = csv.DictWriter(dest, fieldnames=reader.fieldnames, lineterminator="\n")
                writer.writeheader()
                for r in reader:
                    r["yaw" if case == "forward" else "forward"] = "0"
                    writer.writerow(r)
        for ctrl in ("mpc21", "dagger"):
            for dt in ("1", "0.5") if case == "arena" else ("1",):
                name = f"{case}-{ctrl}-{dt}"
                dst = out / name
                cmd = [
                    "./build/traybot",
                    "drive",
                    "--controller",
                    ctrl,
                    "--dt-ms",
                    dt,
                    "--hardware",
                    "d250",
                    "--drive-profile",
                    "standard",
                    "--inputs",
                    str(src),
                    "--duration-s",
                    "60",
                    "--headless",
                    "--out",
                    str(dst),
                ]
                if case == "arena":
                    cmd += ["--terrain", "arena"]
                proc = subprocess.run(cmd, check=False)
                if proc.returncode not in (0, 1):
                    proc.check_returncode()
                m = json.loads((dst / "metrics.json").read_text())
                if not m["valid"] or m["end"] == "numeric" or m["trial"]["controller"] != ctrl:
                    raise ValueError(name)
                if dt == "1":
                    row, x = analyze(dst, name)
                    if case == "arena":
                        series[ctrl] = x
                else:
                    row = dict(
                        case=name,
                        end=m["end"],
                        seconds=m["duration_s"],
                        peak_mm=m["ball_peak_mm"],
                        rms_mm=m["ball_rms_mm"],
                    )
                rows.append(row)
    with (out / "results.tsv").open("x") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[k for k in rows[0] if k != "peak_mm"] + ["peak_mm"],
            delimiter="\t",
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(rows)
    plot(series, out / "comparison.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    main(parser.parse_args().out)
