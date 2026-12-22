"""重放同一条 Xbox 指令，比较估计器修复前后与 V2.1。"""

from pathlib import Path
import sys
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from manual import frozen, policies, run


def plot(path):
    arms = policies()
    c = frozen()[0]
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False})
    fig, ax = plt.subplots(3, 1, figsize=(12, 7.2), layout="constrained", sharex=True)
    fig.suptitle("同一段手柄操作  ·  D250 标准档", x=0.055, ha="left", weight="bold", fontsize=17)
    for label, key, enhanced, color in [
        ("V4 旧入口", "dagger", False, "#b94930"),
        ("V4 修复后", "dagger", True, "#137b91"),
        ("V2.1", "mpc21", True, "#473694"),
    ]:
        _, x, _ = run(c, arms[key], enhanced=enhanced)
        t = np.arange(1, len(x) + 1) * 0.001
        y = np.linalg.norm(x[:, 2:4], axis=1) * 1000
        for a, v in zip(ax, [np.rad2deg(x[:, 0]), y, y], strict=True):
            if a is ax[2] and key == "dagger" and not enhanced:
                continue
            a.plot(t, v, lw=1.05, color=color, label=label, alpha=0.9)
    for a, caption in zip(ax, ["云台俯仰角 (°)", "球距 (mm)", "球距细节 (mm)"], strict=True):
        a.grid(alpha=0.16)
        a.set_ylabel(caption)
        a.set_xlim(0, 60)
        a.spines[["top", "right"]].set_visible(False)
    ax[0].legend(frameon=False, ncol=3, loc="upper right", bbox_to_anchor=(1, 1.26))
    ax[2].legend(frameon=False, ncol=2, loc="upper right")
    ax[2].set_xlabel("仿真时间 (s)")
    fig.savefig(path, dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(sys.argv[1]))
