"""汇总 1a 实际暴露、更新和复测。只读已结束的训练，不挑检查点。"""

import csv
import gzip
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from v76pure_audit import table
from v76pure_course import QUOTA, plan


def read(path):
    with (gzip.open(path, "rt") if path.suffix == ".gz" else path.open()) as f:
        return list(csv.DictReader(f, delimiter="\t"))


def coverage(root, cycles, curriculum="flat"):
    result = []
    for cycle in range(cycles):
        items = []
        for bank in range(5 * cycle, 5 * cycle + 5):
            items.extend(read(root / f"episodes-{bank:03d}.tsv.gz"))
        for name, quota in QUOTA[curriculum].items():
            rows = [r for r in items if r["group"] == name]
            steps = sum(int(r["steps"]) for r in rows)
            lanes = len({r["seed"] for r in rows})
            assert steps == quota * 6400 and lanes == quota
            outcomes = Counter(r["end"] for r in rows)
            result.append(dict(
                batch=(cycle+1)*250, group=name, lanes=lanes, steps=steps,
                designs=len({(r["height"], r["mode"]) for r in rows}),
                attempts=len(rows), complete=outcomes["time"], truncated=outcomes["bank"],
                failed=len(rows)-outcomes["time"]-outcomes["bank"],
                tilt=outcomes["tilt"], full_hold=sum(bool(r["mm128"]) for r in rows),
                fast_reverse_brake=sum(int(r["fast_brake"]) for r in rows if r["deck"] == "reverse"),
                returned=sum(bool(r["return_s"]) for r in rows if r["pushed"] == "1"),
                **{k: sum(int(r[k]) for r in rows) for k in (
                    "fast", "full_turn", "inner_low_ms", "park_steps", "restart", "pushed"
                )},
                **{k: sum(float(r[k])*int(r["steps"]) for r in rows)/steps
                   for k in ("raw_ev", "raw_ew", "ev", "ew")},
            ))
            if curriculum in ("road", "road_r"):
                result[-1].update(
                    **{k: sum(int(r[k]) for r in rows) for k in
                       ("entered", "loaded_entry", "turn_entry", "slope_stop", "parking_16_40",
                        "landed", "air_ms_l", "air_ms_r", "left", "right")},
                    recovery800=sum(int(r["event_steps"]) == 40 for r in rows),
                    slope_attempts=sum(r["task"] == "slope_stop" for r in rows),
                    restart_complete=sum(r["task"] == "restart" and r["end"] == "time" for r in rows),
                )
    return result


def windowed(rows, width=500):
    result = []
    for batch in range(width, len(rows)+1, width):
        data = rows[batch-width:batch]
        def values(k):
            return np.array([float(r[k]) for r in data if r[k]])
        row = dict(batch=batch, time_s=float(data[-1]["elapsed"]),
                   failures=int(values("failures").sum()),
                   accepted=int(values("chassis_steps").sum()),
                   backtracked=int((values("chassis_halves")>0).sum()),
                   rejected=int(values("chassis_rejected").sum()),
                   **{k: values(k).mean() for k in (
                       "reward", "ev", "chassis_grad", "value_grad", "speed", "yaw", "sat",
                       "sample_s", "update_s", "chassis_steps"
                   )},
                   **{k: data[-1][k] for k in ("common", "diff", "quiet_common", "quiet_diff")})
        for group in ("all", "scaled", "parked", "driving", "restart"):
            row[group+"_n"] = int(values(group+"_n").sum())
            for kind in ("kl", "proposed"):
                a = values("chassis_"+group+"_"+kind)
                row[group+"_"+kind] = a.max() if len(a) else "NA"
                if kind == "kl" and len(a):
                    assert a.max() <= 0.005
        result.append(row)
    return result


def rest_probe(root, batch, rows):
    """Local read-only diagnostic, never used for training or model selection."""
    import torch
    from v761_eval import actor
    from v76pure_sample import CHASSIS, validate_drive

    torch.set_num_threads(1)
    result = []
    for label in ("ema", "raw"):
        cases = [r for r in rows if r["arm"] == label and r["group"] == "park"]
        assert len(cases) == 18
        w = np.load(root / f"batch-{batch:04d}" / f"{label}.npy")
        validate_drive(w)
        # This probe is at zero shaped reference. The residual gate is exactly zero.
        net = actor(w[:CHASSIS])
        # Six frames at rest, latched, with only the encoder displacement
        # varied. Preserve the true height and density-mode design channels.
        x = torch.zeros(3, len(cases), 134, dtype=torch.float64)
        for i, row in enumerate(cases):
            height, mode = row["id"].split("/")[1].split("-")
            x[:, i, 125] = (int(height) - 830) / 200
            x[:, i, 126] = float(mode == "linear_density")
        x[:, :, 127] = 1
        x[:, :, 123] = torch.tensor([-0.005, 0., 0.005], dtype=x.dtype)[:, None] / 0.15
        with torch.no_grad():
            common = 12 * torch.tanh(net(x)[:, :, 0] / 2).numpy()
        gain = (common[2] - common[0]) / 0.01
        for i, row in enumerate(cases):
            valid = row["end"] == "time" and float(row["locked"]) == 1.0
            estimate = -1000 * common[1, i] / gain[i] if abs(gain[i]) > 1e-6 else None
            result.append(dict(
                batch=batch, arm=label, id=row["id"], offset_rad_s=common[1, i],
                gain_per_m=gain[i], estimated_mm=estimate if estimate is not None else "NA",
                latched_mm=row["latched_mm"] if valid else "NA", net_mm=row["net_mm"],
                abs_error_mm=abs(abs(estimate)-float(row["latched_mm"]))
                if valid and estimate is not None else "NA",
            ))
    return result


def archive_screen(root, out, end, extra=()):
    screens, scores = [], []
    rest = []
    checkpoints = sorted(set(range(500, end+1, 500)) | {end} | set(extra))
    for i in checkpoints:
        monitor = root / f"batch-{i:04d}" / "monitor"
        for row in read(monitor / "summary.tsv"):
            screens.append(dict(batch=i, **row))
        current = read(monitor / "scores.tsv")
        rest.extend(rest_probe(root, i, current))
        for row in current:
            scores.append(dict(batch=i, **row))
    assert len(screens) == 2*len(checkpoints) and len(scores) == 49*len(screens)
    for name, data in (("screen", screens), ("probes", scores)):
        keys = list(dict.fromkeys(k for row in data for k in row))
        table(out / f"{name}.tsv", [{k: r.get(k) or "NA" for k in keys} for r in data])
    table(out / "rest.tsv", rest)


def fast_windows(root, batch, half=False):
    """Split only for diagnosis. Verify the full window against the original evaluator."""
    from concurrent.futures import ThreadPoolExecutor
    from v761_eval import make_plan, simulate

    w = np.load(root / f"batch-{batch:04d}/ema.npy")
    cases = [(n, s) for n, s, _ in make_plan()
             if n.startswith("M3/") and s["profile"] == "level" and s["speed"] == 3]
    assert len(cases) == 10

    def measure(case):
        name, spec = case
        m, x = simulate(w, dict(spec, pure=True, half=half, audit=True))
        dt = 2 if half else 1
        result = dict(batch=batch, half=half, id=name, end=m["end"])
        for tag, start, stop in (("score", 4500, 5800), ("early", 4500, 4800),
                                 ("rest", 4800, 5800), ("late", 9500, 11000)):
            if len(x) >= dt * stop:
                error = x[start*dt-1:stop*dt-1, 6] - 3.0
                result[tag] = abs(error).mean()
                result[tag + "_signed"] = error.mean()
            else:
                result[tag] = result[tag + "_signed"] = "NA"
        if m["end"] == "time":
            assert abs(result["score"] - m["speed_mae"]) < 1e-8
        return result

    with ThreadPoolExecutor(8) as pool:
        return list(pool.map(measure, cases))


def paired(old, new):
    def index(folder):
        source = read(folder / "scores.tsv")
        rows = {(r["half"], r["profile"], r["id"]): r for r in source if r["arm"] == "ema"}
        assert len(rows) == 656
        return rows

    a, b = index(old), index(new)
    assert a.keys() == b.keys()
    result = []
    for key in a:
        before, after = a[key], b[key]
        assert before["seed"] == after["seed"] and before["group"] == after["group"]
        p, q = (r["passed"] == "True" for r in (before, after))
        result.append(dict(
            half=key[0], profile=key[1], group=before["group"], id=key[2],
            outcome=("both" if q else "lost") if p else ("rescued" if q else "neither"),
            **{prefix + k: r[k] or "NA" for prefix, r in (("old_", before), ("", after))
               for k in ("end", "speed", "yaw", "stop", "net_mm", "seconds")},
        ))
    return result


def sport_tail(weights):
    """Append zero requests for diagnosis only. Keep official 90 s unchanged."""
    from v761_eval import make_plan, simulate

    _, spec, cmd = next(c for c in make_plan() if c[0] == "manual/sport-log")
    base = dict(kind="flat", speed=1.2, seed=spec["seed"], sport=True, arena=False, pure=True)
    duration = len(cmd) * 10
    result = []
    for half in (False, True):
        _, original = simulate(weights, dict(base, half=half), cmd)
        _, extra = simulate(weights, dict(base, half=half), np.vstack((cmd, np.zeros((600, 2)))))
        np.testing.assert_array_equal(original, extra[:duration])
        last = original[-1000:]
        tail = abs(extra[duration:, 6])
        result.append(dict(
            half=half, zero_request_s=(np.flatnonzero(cmd.any(1))[-1]+1)*.01,
            stop=np.abs(last[:, 6]).mean(), shaped=np.abs(last[:, 8]).mean(),
            error=np.abs(last[:, 6]-last[:, 8]).mean(), end_v=last[-1, 6], end_ref=last[-1, 8],
            extra_until_below_005_s=.001*(np.flatnonzero(tail > 0.05)[-1]+1),
            last_extra_second=tail[-1000:].mean(),
        ))
    return result


def restart_probe(weights, std, stage="1a", *, revised=False):
    """Same frozen policy and restart inputs. Noise is varied only in this audit."""
    from v76pure_sample import Sampler, metrics

    specs = [s for bank in range(5) for s in plan(stage, bank, 1, 9, revised=revised)
             if s["task"] == "restart"]
    assert specs
    z = np.random.default_rng(1650100000).standard_normal((len(specs), 1600, 4), dtype="f")
    z[..., 2:] = 0
    fixed = z.copy()
    fixed[..., :2] *= std
    result = []
    for scale in ((1., "adaptive", 0.) if revised else (1., 0.)):
        pool = Sampler(specs)
        rows = np.concatenate([
            pool.adaptive(weights, z[:, j:j+800], std)[0] if scale == "adaptive"
            else pool.collect(weights, noise=fixed[:, j:j+800]*scale)
            for j in (0, 800)], axis=1)
        m = metrics(rows)
        for i, s in enumerate(specs):
            valid = m["episode"][i] == 0
            latch = m["parked"][i, valid]
            result.append(dict(
                seed=s["seed"], scale=scale, height=s["height"], mode=s["mode"],
                completed=int(valid.all() and m["end"][i,-1] == 1),
                locked_steps=latch.sum(), locked_before_restart=sum(
                    int(k < len(latch) and latch[k] == 1) for k in (649, 1099)
                ),
            ))
    return result


def report(root, old, out):
    out.mkdir()
    config = json.loads((root / "config.json").read_text())
    rows = read(root / "updates.tsv")
    n = config["steps"]
    assert n == len(rows) == 6500
    assert all(int(r["batch"]) == i+1 and int(r["all_n"]) == 6144 for i, r in enumerate(rows))
    windows = windowed(rows)
    table(out / "windows.tsv", windows)
    actual = coverage(root, n//250)
    assert sum(x["failed"] for x in actual) == sum(r["failures"] for r in windows)
    table(out / "coverage.tsv", actual)
    archive_screen(root, out, n)
    w = np.load(root / f"batch-{n:04d}/ema.npy")
    table(out / "sport.tsv", sport_tail(w))
    table(out / "restart.tsv", restart_probe(w, [float(rows[-1][k]) for k in ("common", "diff")]))
    table(out / "fast.tsv", fast_windows(root, 3500) + fast_windows(root, n)
          + fast_windows(root, n, True))
    gates = read(root / "final/summary.tsv")
    assert len(gates) == 4 and len(read(root / "final/scores.tsv")) == 1312
    table(out / "paired.tsv", paired(old, root / "final"))
    print(n, "batches", n*6144, "steps", sum(x["failed"] for x in actual), "terminations")
    print("accepted", sum(r["accepted"] for r in windows), "rejected", sum(r["rejected"] for r in windows))
    for gate in gates:
        print(gate["arm"], gate["half"], gate["advance"])


if __name__ == "__main__":
    report(*(Path(x) for x in sys.argv[1:]))
