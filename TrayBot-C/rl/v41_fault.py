"""光幕遮挡缺失。每个方向单独清空遮挡位，保留光幕采样及排队延迟。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
from e6 import check, read, write
from manual import run
from student import HIDDEN, INPUTS
from v4 import actor, load
from v41_dual import HOME, arms
from v41_gain import adjust
from v41_trim import shift


def startup_delta(i):
    # Reconstruct the archived pre-calibration layer. Keep the final output bias fixed.
    raw = load(HOME / ("match", "second", "third")[i] / "joint-4.npz")
    table = read(HOME / "trim/calibration.tsv")
    opt = min(
        (r for r in table if r["arm"] == f"m{i}" and r["iteration"] == "1"),
        key=lambda r: abs(float(r["speed"])),
    )
    pre = adjust(adjust(shift(raw, float(opt["bias"])), 1.18), 1.2, True)
    w = load(HOME / f"start/start-{i + 3}.npz")
    n = INPUTS * HIDDEN
    delta = (w[:n] - pre[:n]).reshape(HIDDEN, INPUTS)
    ix = [44 * j + k for j in range(6) for k in [24, 25]]
    check(not np.delete(delta, ix, axis=1).any(), "首层存在其他改动")
    np.testing.assert_allclose(w[n : n + HIDDEN] - pre[n : n + HIDDEN], -delta.sum(1), atol=1e-6)
    return w[: n + HIDDEN] - pre[: n + HIDDEN]


@torch.no_grad()
def direct(net, ablate, s):
    if not len(s):
        return 0.0
    inp = torch.from_numpy(s[:, :285].copy())
    return float(((net(inp) - ablate(inp)) * torch.tensor([8, 8, 4, 4])).abs().max())


def study(out):
    out.mkdir()
    models = list(arms())
    delta = [startup_delta(i) for i in range(3)]
    nets = {}
    for name, _, w in models[1:]:
        alt = w.copy()
        d = delta[int(name[1]) - 1]
        alt[: len(d)] -= d
        nets[name] = actor(w, "cpu"), actor(alt, "cpu")

    def test(job):
        (name, policy, w), mode, half = job
        cmd = np.zeros((720, 2))
        cmd[50:520, 0] = 1.8
        if mode == "turn":
            cmd[210:425, 1] = 0.7
        if mode == "stop":
            cmd[:] = 0
        c = {"id": mode, "seed": 92100000, "sport": True, "arena": False}
        t = 3100
        rows = []
        for axis, length in [(0, 0)] + [(k, n) for k in (1, 2, 3) for n in (50, 100, 200, 500)]:
            opts = {"blank": [t, t + length, axis]} if axis else {}
            m, x, s = run(c, (policy, w), half, cmd, diagnose=True, enhanced=True, **opts)
            if not axis:
                base = x
                check(m["end"] == "time", m["end"])
            else:
                np.testing.assert_array_equal(base[:t], x[:t])
            invalid = (x[t:, 28:30] == 0).sum(0)
            if length >= 100:
                check(all(bool(invalid[k]) == bool(axis & (1 << k)) for k in (0, 1)), (invalid, axis))
            if name in nets:
                direct_error = direct(*nets[name], s[t // 5 : (t + length + 100) // 5])
                if not axis:
                    check(direct_error < 1e-4, direct_error)
            else:
                direct_error = None
            n = min(len(x), t + 1300)
            a = x[t:n]
            rows.append(
                {
                    "arm": name,
                    "half": half,
                    "mode": mode,
                    "axes": axis,
                    "ms": length,
                    "end": m["end"],
                    "seconds": m["duration_s"],
                    "invalid_x": invalid[0],
                    "invalid_y": invalid[1],
                    "speed": x[t - 1, 6],
                    "peak": m["ball_peak_mm"],
                    "local_peak": np.linalg.norm(a[:, 2:4], axis=1).max() * 1000,
                    "speed_mae": abs(a[:, 6] - a[:, 8]).mean(),
                    "direct_Nm": direct_error,
                    "max_diff_Nm": abs(a[:, 14:18] - base[t:n, 14:18]).max(),
                    "recovered": bool((x[-1, 28:30] > 0).all() and m["end"] == "time"),
                }
            )
            if m["end"] != "time":
                np.savez_compressed(
                    out / f"{name}-{mode}-{axis}-{length}-{int(half)}.npz", trace=x[t - 200 :]
                )
        return rows

    with ThreadPoolExecutor(8) as pool:
        data = list(
            pool.map(
                test,
                [
                    (a, m, h)
                    for a in models
                    for m in ["straight", "turn", "stop"]
                    for h in ([False, True] if a[0].startswith(("P1", "D1", "mpc")) else [False])
                ],
            )
        )
    rows = [v for group in data for v in group]
    write(out / "fault.tsv", rows)
    print(len(rows), sum(r["end"] != "time" for r in rows), "terminated")


if __name__ == "__main__":
    study(Path(sys.argv[1]))
