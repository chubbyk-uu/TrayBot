"""仅供解释静态零点的离线探针，不修改网络或部署输入。"""

from pathlib import Path

import numpy as np
from v8_archive import read, save


def gains(weight, cases):
    # At this symmetric rest state the two mirror passes agree on the common axis.
    # Six instantaneous and historical frames are zero. Move only the latched origin.
    x = np.zeros((len(cases), 3, 134), dtype=float)
    for j, row in enumerate(cases):
        height, mode = row["id"].split("/")[1].split("-")
        x[j, :, 125] = (float(height) - 830) / 200
        x[j, :, 126] = float(mode == "linear_density")
    x[:, :, 127] = 1.0
    x[:, :, 123] = np.array([-0.005, 0.0, 0.005]) / 0.15
    i = 0
    for m in (256, 128, 2):
        n = x.shape[-1]
        w = weight[i : i + m * n].reshape(m, n)
        i += m * n
        x = x @ w.T + weight[i : i + m]
        i += m
        if m > 2:
            x = np.maximum(0.0, x) + np.expm1(np.minimum(x, 0.0))
    assert i == len(weight)
    y = 12 * np.tanh(0.5 * x[:, :, 0])
    return y[:, 1], (y[:, 2] - y[:, 0]) / 0.01


def probe(root, out):
    rows = []
    for path in sorted(root.glob("[0-9]*/flat.tsv")):
        cases = [r for r in read(path) if r["group"] == "park"]
        assert len(cases) == 18
        offset, gain = gains(np.load(path.parent / "ema.npy"), cases)
        for r, u, k in zip(cases, offset, gain):
            rows.append(
                dict(
                    batch=int(path.parent.name),
                    id=r["id"],
                    seconds=r["seconds"],
                    end=r["end"],
                    latched_ms=r.get("latched_ms", ""),
                    locked=r["locked"],
                    net_mm=r["net_mm"],
                    common_rad_s=u,
                    slope_per_m=k,
                    linear_zero_mm=-1000 * u / k if abs(k) > 1e-6 else None,
                )
            )
    save(out, rows)


def stability(root, out):
    """Keep the latch, actual drift and uninterrupted saturation separate."""
    from v8_grade import DESIGNS, rollout, setup
    from v76pure_sample import metrics, native

    cases = [r for r in read(root / "flat.tsv") if r["group"] == "park"]
    park = []
    for row in cases:
        h, m = row["id"].split("/")[1].split("-")
        park.append(setup(int(h), m, speed=0.0, seconds=128, seed=int(row["seed"])))
    assert len(park) == 18
    drive = [
        setup(h, m, speed=3.0, yaw=0.6, maneuver="turn", seed=2016001000 + i)
        for i, (h, m) in enumerate(DESIGNS)
    ]
    drive += [
        setup(h, m, kind, grade=20, length=7.0, start=2.4, seed=2016002000 + i)
        for i, (h, m) in enumerate(DESIGNS)
        for kind in ("uphill", "downhill")
    ]
    w = np.load(root / "ema.npy")
    rows = []
    for specs in (park, drive):
        for s, data in zip(specs, rollout(specs, w), strict=True):
            m = metrics(data)
            n = int((m["episode"] == 0).sum())

            def longest(sel):
                return int(np.diff(np.flatnonzero(np.r_[True, ~sel[:n], True])).max() - 1)

            locked = m["parked"][:n] > 0.5
            end = native.reasons[int(m["end"][n - 1])]
            rows.append(
                dict(
                    group=("park" if not s["speed"] else "turn" if s["kind"] == "flat" else s["kind"]),
                    height=s["height"],
                    mode=s["mode"],
                    seed=s["seed"],
                    end=end,
                    decisions=n,
                    lock_count=int(locked.sum()),
                    longest_lock_ms=20 * longest(locked),
                    longest_full_sat_ms=20 * longest(m["sat"] > 0.99),
                    mean_abs_v_last_s=float(np.mean(abs(m["v"][n - 50 : n]))),
                    net_mm=float(1000 * np.hypot(m["x"][n - 1], m["y"][n - 1])),
                    displacement_last_s_mm=float(
                        1000 * np.hypot(m["x"][n - 1] - m["x"][n - 51], m["y"][n - 1] - m["y"][n - 51])
                    )
                    if n > 50
                    else None,
                )
            )
    save(out, rows)
    for kind in ("park", "turn", "uphill", "downhill"):
        subset = [r for r in rows if r["group"] == kind]
        print(
            kind,
            len(subset),
            sum(r["end"] == "time" for r in subset),
            min(r["longest_lock_ms"] for r in subset),
            max(r["longest_full_sat_ms"] for r in subset),
            max(r["mean_abs_v_last_s"] for r in subset),
            max(r["net_mm"] for r in subset),
        )


if __name__ == "__main__":
    import sys

    probe(Path(sys.argv[1]), Path(sys.argv[2]))
    if len(sys.argv) == 4:
        stability(sorted(Path(sys.argv[1]).glob("[0-9]*/flat.tsv"))[-1].parent, Path(sys.argv[3]))
