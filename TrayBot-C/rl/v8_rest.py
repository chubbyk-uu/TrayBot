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


def trace_worst(root, out):
    """Replay the largest parking error in each scheduled diagnostic from its initial state."""
    from v8_grade import first, rollout, setup
    from v76pure_reward import terms
    from v76pure_sample import inputs, metrics, native

    rows = []
    traces = []
    for f in sorted(root.glob("[0-9]*/flat.tsv")):
        cases = [r for r in read(f) if r["group"] == "park"]
        case = max(cases, key=lambda r: float(r["net_mm"]))
        height, mode = case["id"].split("/")[1].split("-")
        spec = setup(int(height), mode, speed=0.0, seconds=128, seed=int(case["seed"]))
        w = np.load(f.parent / "ema.npy")
        data = rollout([spec], w)[0]
        data = data[metrics(data)["episode"] == 0]
        m = metrics(data)
        x = inputs(data)
        u = x["chassis"]
        assert native.reasons[int(m["end"][-1])] == case["end"]
        np.testing.assert_allclose(
            1000 * np.hypot(m["x"][-1], m["y"][-1]), float(case["net_mm"]), atol=1e-3, rtol=1e-6
        )
        assert (m["raw_v"] == 0).all() and (m["raw_w"] == 0).all()
        park = terms(m)["park"]
        clipped = abs(u[:, 123]) >= 5
        result = dict(
            batch=int(f.parent.name),
            id=case["id"],
            seed=spec["seed"],
            end=case["end"],
            net_mm=case["net_mm"],
            sat=case["sat"],
            seconds=case["seconds"],
            last_v=m["v"][-50:].mean(),
            last_position_input_m=0.15 * u[-1, 123],
            last_reward=park[-50:].mean(),
            position_clip_s=clipped.sum() * 0.02,
        )
        for name, flags in (
            ("latched", u[:, 127] > 0.5),
            ("ten_mm", abs(m["x"]) > 0.01),
            ("fifty_mm", abs(m["x"]) > 0.05),
            ("clip", clipped),
        ):
            i = first(flags)
            result[name + "_s"] = None if i is None else 0.02 * (i + int(name.endswith("_mm")))
        rows.append(result)
        # Preserve full fixed-clock position, velocity, latch and command through first exit.
        detail = np.column_stack(
            (
                np.full(len(m["v"]), result["batch"]),
                np.arange(len(m["v"])),
                u[:, 127],
                u[:, 123] * 0.15,
                u[:, 118] * 0.4,
                x["mean"][:, 0],
                m["pitch"],
                m["v"],
                m["x"],
                m["wheel_peak"],
                m["sat"],
                park,
            )
        )
        traces.append(detail.astype("<f4"))
    save(out / "worst.tsv.gz", rows)
    import gzip
    import io

    b = io.BytesIO()
    np.save(b, np.concatenate(traces))
    (out / "worst.npy.gz").write_bytes(gzip.compress(b.getvalue(), mtime=0))
    (out / "worst-fields.txt").write_text(
        "batch tick latch encoder_m error_mps common_raw pitch_rad v_mps x_m wheel_Nm sat park_reward\n"
    )
    print("128 s parking probes", len(rows), "worst", max(float(r["net_mm"]) for r in rows))


if __name__ == "__main__":
    import sys

    probe(Path(sys.argv[1]), Path(sys.argv[2]))
    if len(sys.argv) in (4, 5):
        stability(sorted(Path(sys.argv[1]).glob("[0-9]*/flat.tsv"))[-1].parent, Path(sys.argv[3]))
    if len(sys.argv) == 5 and sys.argv[4] == "--trace":
        trace_worst(Path(sys.argv[1]), Path(sys.argv[3]).parent)
