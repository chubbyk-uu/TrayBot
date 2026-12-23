"""Phase A 的曲线、额外长测和冻结复核。不会启动训练。"""

import sys
from pathlib import Path
import shutil
import gzip
import numpy as np
from e6 import read, write, check, digest, REF
from v7 import pool, S, N, T, SEED
from v7_a import plan, BATCHES, metrics, evaluate, parked


def extended(w, h, folder=None):
    # Extend one case from each type without changing the initial state or
    # the original impulse. The extra probes do not participate in selection.
    ids = [0, 6, 14, 15, 22, 23]
    run = pool(len(ids), False, h).rollout(
        w, False, np.zeros((len(ids), 6400, 4), "f"), plan()[ids], 6400, 0, False
    )
    rows = []
    for i, b in zip(ids, run, strict=True):
        if folder:
            np.savez_compressed(folder / f"extended-{i}-{int(h)}.npz", trace=b[:, 2 * S :])
        rows.append(dict(case=i, half=h, **metrics(b)))
    return rows


def drift(z):
    records = []
    for path in sorted([*z.glob("park-*.npz"), *z.glob("extended-*.npz")]):
        m = np.load(path)["trace"][:, 8:].astype(float)
        if not np.all(m[:, 0] > 0):
            continue
        pos = m[:, 14:16] * 1000
        angle = np.rad2deg(m[-1200:, 17:19])
        window = (angle - angle.mean(0)) * np.hanning(len(angle))[:, None]
        freq = (np.abs(np.fft.rfft(window, axis=0))[1:].argmax(0) + 1) * 50 / len(angle)
        records.append(
            dict(
                trace=path.stem,
                x10=pos[499, 0],
                x64=pos[3199, 0],
                x104=pos[5199, 0],
                x128=pos[-1, 0],
                y128=pos[-1, 1],
                last24_range_x=np.ptp(pos[-1200:, 0]),
                pitch_pp=np.ptp(angle[:, 0]),
                roll_pp=np.ptp(angle[:, 1]),
                pitch_hz=freq[0],
                roll_hz=freq[1],
            )
        )
    return records


def plot(out):
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib import font_manager

    available = {f.name for f in font_manager.fontManager.ttflist}
    fonts = ["Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Zen Hei", "SimHei"]
    font = next((s for s in fonts if s in available), None)
    if not font:
        print("没有中文字体，保留数值表")
        return
    plt.rcParams.update({"font.family": font, "axes.unicode_minus": False, "font.size": 10})
    curve = [r for r in read(out / "curve.tsv") if int(r["batch"]) >= 0 and r["half"] == "False"]
    history = read(out / "updates.tsv")

    def col(rows, k):
        return np.array([float(r[k]) for r in rows])

    x = col(curve, "batch") * N * T / 1e6
    xx = col(history, "batch") * N * T / 1e6
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.6), layout="constrained")
    fig.suptitle("TrayBot V7   |   Phase A 单种子训练与关探索复测", fontsize=16)

    def two(ax, x, y, z, l1, l2, title):
        ax.plot(x, y, label=l1, color="#1869ad", lw=2)
        ax.plot(x, z, label=l2, color="#c55613", lw=1.9, ls="--")
        ax.legend(frameon=False, fontsize=9)
        ax.set_title(title, loc="left")

    a, b, c, d = axes.flat
    two(
        a,
        x,
        col(curve, "standing") + col(curve, "pushed"),
        col(curve, "passed"),
        "站满 10 秒",
        "站满且 RMS < 10 mm",
        "开发集场数（共 24 场）",
    )
    a.set_ylim(-1, 26)
    two(
        b,
        x,
        col(curve, "rms_all"),
        col(curve, "worst"),
        "逐场均值",
        "最差一场",
        "球距 RMS（mm，含失败前轨迹）",
    )
    b.axhline(10, color="#555", alpha=0.6, lw=0.9)
    c.plot(xx.reshape(-1, 20).mean(1), col(history, "reward").reshape(-1, 20).mean(1), color="#09786a")
    c.set_title("每拍训练奖励（每 20 批平均）", loc="left")
    for k, name, color in [
        ("wheel", "轮端", "#1869ad"),
        ("pitch", "俯仰", "#c55613"),
        ("roll", "横滚", "#09786a"),
    ]:
        d.plot(xx, col(history, k), label=name, color=color)
    d.legend(frameon=False)
    d.set_title("压缩前探索标准差", loc="left")
    cutoff = next(t for t, r in zip(xx, history) if r["soft"] == "False")
    for ax in axes.flat:
        ax.grid(axis="y", alpha=0.2)
        ax.set_xlim(0, x[-1])
        ax.set_xlabel("百万决策步")
        ax.axvspan(0, cutoff, color="#cdb89b", alpha=0.17)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    fig.savefig(out / "learning.png", dpi=150)
    plt.close(fig)


def archive(z, out):
    out.mkdir(parents=True)
    for f in ["actor-3000.npy", "curve.tsv", "dev.tsv", "updates.tsv", "plan.tsv", "park.tsv"]:
        shutil.copyfile(z / f, out / f)
    w = np.load(out / "actor-3000.npy")
    for f in ["episodes.tsv"]:
        blob = (z / f).read_bytes()
        path = out / (f + ".gz")
        path.write_bytes(gzip.compress(blob, mtime=0))
        check(gzip.decompress(path.read_bytes()) == blob, f)
    rows = []
    for h in (False, True):
        rows.extend(extended(w, h, z))
    write(out / "long.tsv", rows)
    # Keep the last second of the first physical failure at each checkpoint.
    traces = {}
    for f in sorted(z.glob("dev-*.npz")):
        b = np.load(f)["trace"]
        idx = np.argwhere(b[:, :, 9] > 1)
        if len(idx):
            i, t = idx[0]
            traces[f.stem + f"-case{i}"] = b[i, max(0, t - 49) : t + 1, :-1]
    if traces:
        np.savez_compressed(out / "failures.npz", **traces)
    write(out / "drift.tsv", drift(z))
    plot(out)
    (out / "sha256.txt").write_text("".join(f"{digest(p)}  {p.name}\n" for p in sorted(out.iterdir())))


def verify(out):
    for row in (out / "sha256.txt").read_text().splitlines():
        sha, name = row.split()
        check(digest(out / name) == sha, name)
    w = np.load(out / "actor-3000.npy")
    updates = read(out / "updates.tsv")
    check(
        len(updates) == BATCHES
        and float(updates[-1]["difficulty"]) == 1
        and updates[-1]["soft"] == "False",
        "预算或课程",
    )
    with gzip.open(out / "episodes.tsv.gz", "rt") as f:
        next(f)
        episodes = [line.split() for line in f]
    seeds = [int(a[0]) for a in episodes]
    check(
        min(seeds) == SEED and len(seeds) == len(set(seeds)) == sum(int(r["ended"]) for r in updates),
        "重置种子",
    )
    remaining = N * T * BATCHES - sum(int(r[2]) for r in episodes)
    check(0 <= remaining < N * 500, "步数统计")
    check(sum(int(r[3]) == 1 for r in episodes) == sum(int(r["finished"]) for r in updates), "完整训练局")
    for h in (False, True):
        tests = evaluate(pool(train=False, half=h), w, BATCHES, h)
        for table, found in [("dev", tests), ("park", [parked(w, h)]), ("long", extended(w, h))]:
            old = [
                r
                for r in read(out / (table + ".tsv"))
                if r["half"] == str(h) and int(r.get("batch", BATCHES)) == BATCHES
            ]
            for r, q in zip(old, found, strict=True):
                check(all(r[k] == str(v) for k, v in q.items()), (table, h, r))
        print("half", h, "严格开发、驻车和追加长测一致")
    print("采样预算", N * T * BATCHES, "已结束局", len(episodes), "批末在途步数", remaining)


if __name__ == "__main__":
    folder = REF / "rl-v7/phase-a"
    if len(sys.argv) == 3:
        archive(Path(sys.argv[1]), Path(sys.argv[2]))
    else:
        verify(folder)
