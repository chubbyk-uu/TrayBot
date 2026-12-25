"""从完整 1b 运行目录汇总训练、平地回归与道路得失。不选择检查点。"""

import gzip
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np
from v76pure_audit import table
from v76pure_course import plan
from v76pure_report import (
    archive_screen, coverage, fast_windows, paired, read, restart_probe, windowed,
)

END = 3250
PROFILES = ("level", "follow")


def compare(base, test, *, fixed_mpc=False):
    def index(folder, mpc=False):
        rows = read(folder / ("mpc-fixed.tsv" if mpc else "roads.tsv"))
        idx = {(r["half"], r["profile"], r["id"]): r for r in rows}
        assert len(idx) == len(rows) == (192 if mpc else 296)
        return {k: r for k, r in idx.items() if not fixed_mpc or k[2].count("/") == 1}

    a, b = index(base, fixed_mpc), index(test)
    assert a.keys() == b.keys()
    results, pairs = [], []
    for half in ("False", "True"):
        for profile in PROFILES:
            keys = [k for k in a if k[:2] == (half, profile) and k[2].count("/") == 1]
            assert len(keys) == 48
            both = []
            for k in keys:
                p, q = a[k], b[k]
                assert p["seed"] == q["seed"] and p["v_ref"] == q["v_ref"]
                old, new = p["passed"] == "True", q["passed"] == "True"
                if old and new:
                    both.append(k)
                pairs.append(dict(
                    half=half, profile=profile, id=k[2],
                    outcome=("both" if new else "lost") if old else ("rescued" if new else "neither"),
                    **{tag + f: r[f] or "NA" for r, tag in ((p, "a_"), (q, "b_")) for f in
                       ("end", "issues", "seconds", "speed", "yaw", "stop", "lean")},
                ))
            results.append(dict(
                half=half, profile=profile, both=len(both),
                **{tag + key: np.mean([float(idx[k][key]) for k in both])
                   for tag, idx in (("a_", a), ("b_", b)) for key in ("speed", "yaw", "stop", "lean")},
            ))
    return pairs, results


def impulse_pairs(arms):
    """Isolate the response to the pulse from the nominal velocity error."""
    from v761_eval import simulate
    from v761b_eval import roads

    rows = []
    for arm, w in arms.items():
        for half in (False, True):
            k = 1 + int(half)
            for name, spec in roads():
                if "push_x_Ns" not in spec.get("challenge", {}):
                    continue
                cfg = dict(spec, pure=True, audit=True, half=half, profile="level")
                control = cfg["challenge"].copy()
                pulse = control.pop("push_x_Ns")
                _, x = simulate(w, cfg)
                _, y = simulate(w, dict(cfg, challenge=control))
                assert min(len(x), len(y)) >= 5800*k
                np.testing.assert_array_equal(x[:5000*k, 6], y[:5000*k, 6])
                row = dict(arm=arm, half=half, id=name, impulse=pulse)
                for label, begin, end in (("full", 4500, 5800), ("impact", 5000, 5200),
                                          ("recovery", 5200, 5800)):
                    window = slice(begin*k-1, end*k-1)
                    a, b = x[window, 6], y[window, 6]
                    row[label] = np.abs(a-spec["speed"]).mean()
                    row[label+"_none"] = np.abs(b-spec["speed"]).mean()
                    row[label+"_delta"] = np.abs(a-b).mean()
                rows.append(row)
    return rows


def values(root):
    partial = []
    for bank in range(END // 50):
        rows = read(root / f"values-{bank:03d}.tsv")
        assert sum(int(r["n"]) for r in rows) == 50*6144
        for group in sorted({r["group"] for r in rows}):
            g = [r for r in rows if r["group"] == group]
            def total(k):
                return sum(float(r[k]) for r in g)
            n = int(total("n"))
            mean = total("err") / n
            variance = total("target2")/n - (total("target")/n)**2
            ev = 1 - (total("err2")/n - mean**2)/variance if variance > 1e-6 else "NA"
            fails = int(total("failures"))
            partial.append(dict(bank=bank, group=group, n=n, bias=mean, rms=np.sqrt(total("err2")/n),
                                ev=ev, failures=fails, terminal_bias=total("terminal_error")/fails if fails else "NA"))
    return partial


def events(root, out, revised=False):
    with gzip.open(root / "course.jsonl.gz", "rt") as f:
        banks = [json.loads(line) for line in f]
    assert len(banks) == END//50
    seen, data, parking, scripts = set(), [], [], []
    for i, bank in enumerate(banks):
        level = min(1, i/15)
        assert bank["bank"] == i and bank["level"] == level
        assert bank["specs"] == plan("1b", i, level, 0, revised=revised)
        specs = {s["seed"]: s for s in bank["specs"]}
        assert len(specs) == 48 and not seen.intersection(specs)
        seen.update(specs)
        for r in read(root / f"episodes-{i:03d}.tsv.gz"):
            spec = specs[int(r["seed"])]
            kind = r["kind"]
            if r["group"] == "disturbance":
                kind = "none" if r["task"] == "unforced" else "push_x" if spec["push"][0] else "push_y"
            mu = spec["challenge"].get("wheel_mu", "nominal")
            if "friction" in spec:
                sequence = spec["friction"]
                mu = sequence[int(r["episode"]) % len(sequence)]
            if r["group"] == "script":
                scripts.append(dict(bank=i, speed=spec["speed"], yaw=spec.get("yaw", 0),
                                    **{k: r[k] for k in ("seed", "task", "deck", "height", "mode",
                                       "episode", "steps", "end", "fast", "fast_brake", "ev", "ew")}))
            if r["group"] == "park":
                parking.append(dict(bank=i, **{k: r[k] or "NA" for k in
                    ("seed", "height", "mode", "task", "steps", "end", "pushed", "park_steps",
                     "restart", "return_s", "mm16", "mm64", "mm128", "pitch_std", "roll_std")}))
            if r["group"] in ("single", "combined", "disturbance", "arena"):
                data.append(dict(
                    bank=i, event=kind, mu=mu, side=spec.get("side", "both"),
                    sharp=spec.get("sharp", False), speed=spec["speed"], grade=spec.get("grade", 0.),
                    push_nominal=max(map(abs, spec.get("push", [0.]))),
                    **{k: r[k] or "NA" for k in ("seed", "group", "task", "episode", "steps", "end",
                       "entered", "pushed", "turn_entry", "loaded_entry", "front", "rear", "event_steps",
                       "early_mae", "recovery_mae", "left", "right", "air_ms_l", "air_ms_r", "landed",
                       "slope_stop", "parking_16_40", "ev", "ew", "raw_ev", "raw_ew")},
                ))
    table(out / "events.tsv", data)
    table(out / "parking.tsv", parking)
    table(out / "scripts.tsv", scripts)
    if revised:
        # One lane can now produce several different friction conditions.
        # Account for time at risk as well as the number of resets.
        groups = {}
        for r in data:
            if r["bank"] >= 15 and r["mu"] != "nominal":
                groups.setdefault((r["event"], r["mu"]), []).append(r)
        exposure = []
        for (kind, mu), rows in sorted(groups.items()):
            failed = [r for r in rows if r["end"] not in ("time", "bank")]
            exposure.append(dict(
                kind=kind, mu=mu, lanes=len({r["seed"] for r in rows}), attempts=len(rows),
                steps=sum(int(r["steps"]) for r in rows), failed=len(failed),
                failed_1s=sum(int(r["steps"]) <= 50 for r in failed),
                failed_2s=sum(int(r["steps"]) <= 100 for r in failed),
                complete=sum(r["end"] == "time" for r in rows),
                truncated=sum(r["end"] == "bank" for r in rows),
            ))
        # Ten full-difficulty cycles of ten lanes, 50 batches of 128 steps each.
        assert sum(r["steps"] for r in exposure) == 10 * 10 * 50 * 128
        table(out / "friction.tsv", exposure)


def first_regressions(d, out, checks):
    """Reproduce the first EMA loss against 1a in each monitor, without ranking policies."""
    from v761_eval import evaluate, make_plan, simulate
    from v761b_eval import roads

    baseline = {(r["profile"], r["id"]) for r in read(d / "base/roads.tsv")
                if r["half"] == "False" and r["passed"] == "True"}
    saved = set()
    history = []
    for batch in checks:
        p = d / f"road/batch-{batch:04d}"
        rows = read(p / "development/roads.tsv")
        assert len(rows) == 96
        history.extend(dict(batch=batch, **r) for r in rows)
        for r in rows:
            if "road" not in saved and r["passed"] == "False" and (r["profile"], r["id"]) in baseline:
                spec = dict(roads())[r["id"]]
                replay, trace = simulate(np.load(p / "ema.npy"),
                                         dict(spec, pure=True, half=False, profile=r["profile"], audit=True))
                assert not replay["pass"] and replay["end"] == r["end"]
                np.savez_compressed(out / f"first-{batch}-0-{r['profile']}-{r['seed']}.npz",
                                    trace=trace[::5].astype("f"), start_ms=0)
                saved.add("road")
        for r in read(p / "monitor/scores.tsv"):
            if "park" not in saved and r["arm"] == "ema" and r["group"] == "park" and r["passed"] == "False":
                case = next(c for c in make_plan() if c[0] == r["id"])
                replay = evaluate((out, f"first-{batch}", np.load(p / "ema.npy"), False, case), pure=True)
                assert not replay["passed"] and replay["net_mm"] == float(r["net_mm"])
                saved.add("park")
    table(out / "development.tsv", history)


def pack(src, dest):
    with src.open("rb") as f, dest.open("xb") as raw, gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as z:
        shutil.copyfileobj(f, z)


def curves(out, baseline, revised=False, residual=False):
    from v73_plot import AMBER, GREY, INK, SEA, plt, setup

    setup()
    dev = read(out / "road-screen.tsv")
    flat = [dict(batch=0, **r) for r in read(baseline / "summary.tsv") if r["half"] == "False"]
    flat.extend(read(out / "screen.tsv"))
    fig, axes = plt.subplots(2, 2, figsize=(12, 7))
    fig.subplots_adjust(left=.085, right=.965, top=.79, bottom=.12, wspace=.24, hspace=.52)
    stage = "1b-Res" if residual else "1b-R" if revised else "1b"
    fig.text(.055, .92, f"V7.6 Pure {stage}    /    固定球道路训练", fontsize=20, weight="bold")
    fig.text(.055, .86, "第 0 批为 1a 末批    ·    1 ms 仿真    ·    关探索复测    ·    虚线为放行条件",
             color=GREY, size=11)
    for ax, (key, title, threshold) in zip(axes.flat, [
        ("passed", "道路通过数   /   48", 31), ("complete", "道路完赛数   /   48", 40),
        ("max_mm", "18 种构型最大驻车位移   /   mm", 10),
        ("speed", "3 m/s 十车速度 MAE   /   m/s", .020),
    ], strict=True):
        ax.set_title(title, loc="left", pad=11, size=12)
        ax.axhline(threshold, ls=":", lw=1.3, color=INK)
        ax.grid(axis="y", color="#e4e9ed")
        ax.set_xticks([0, 500, 1000, 1500, 2000, 2500, 3250])
        ax.set_xlabel("训练批次")
        if key in ("passed", "complete"):
            counts = [int(r[key]) for r in dev]
            ax.set_ylim(min(threshold-6, min(counts)-1), max(threshold+4, max(counts)+1))
            field, rows, labels = "profile", dev, (("level", "水平盘"), ("follow", "随动盘"))
        else:
            field, rows, labels = "arm", flat, (("ema", "EMA"), ("raw", "原始权重"))
        for (label, name), color, marker, style in zip(
                labels, (SEA, AMBER), ("o", "s"), ("-", "--"), strict=True):
            data = [r for r in rows if r[field] == label]
            ax.plot([int(r["batch"]) for r in data], [float(r[key] or "nan") for r in data],
                    color=color, linestyle=style, marker=marker, markersize=6 if style == "-" else 4,
                    label=name)
        ax.legend(loc="best", frameon=False, ncol=2)
    fig.savefig(out / "curves.png", dpi=145)
    plt.close(fig)


def report(d, out):
    root = d / "road"
    final = root / f"batch-{END:04d}"
    out.mkdir()
    updates = read(root / "updates.tsv")
    assert len(updates) == END and all(int(r["batch"]) == i+1 for i, r in enumerate(updates))
    assert all(r["chassis_steps"] == "0" and float(r["chassis_lr"]) == 0 for r in updates[:50])
    config = json.loads((root / "config.json").read_text())
    revised, residual = config.get("revised", False), config.get("residual", False)
    extra_checks = (100, 250) if revised else ()
    assert float(updates[50]["chassis_lr"]) == (1e-5 if revised else 2e-4/3)
    if revised:
        assert float(updates[149]["chassis_lr"]) == 2e-4/3
    windows = windowed(updates, 250)
    groups = coverage(root, END//250, "road_r" if revised else "road")
    critic = values(root)
    assert sum(x["failures"] for x in windows) == sum(x["failed"] for x in groups) == sum(x["failures"] for x in critic)
    table(out / "windows.tsv", windows)
    table(out / "coverage.tsv", groups)
    table(out / "value.tsv", critic)
    if revised:
        shutil.copyfile(root / "values-000.tsv", out / "warmup.tsv")
    events(root, out, revised)
    archive_screen(root, out, END, extra_checks)
    w = np.load(final / "ema.npy")
    baseline = np.load(root / "initial.npy")
    if residual:
        from v76pure_sample import CHASSIS, ROAD
        baseline = np.load(config["source"])
        for path in [root / "initial.npy", *root.glob("batch-*/*.npy")]:
            checkpoint = np.load(path)
            assert checkpoint.shape == (CHASSIS+ROAD,)
            np.testing.assert_array_equal(checkpoint[:CHASSIS], baseline)
        assert max(float(r["chassis_ratio_error"]) for r in updates) <= 2e-4
        assert all(0 < int(r["all_n"]) <= 6144 for r in updates)
        for name in ("neighbors", "residual"):
            pack(d / f"{name}.tsv", out / f"{name}.tsv.gz")
        shutil.copyfile(d / "mpc-fixed.tsv", out / "mpc-fixed.tsv")
        pairs, both = compare(d, d / "roads", fixed_mpc=True)
        table(out / "vs-mpc-fixed.tsv", pairs)
        table(out / "shared-mpc-fixed.tsv", both)
    table(out / "impulses.tsv", impulse_pairs({"1a": baseline, "1b": w}))
    std = [float(updates[-1][k]) for k in ("common", "diff")]
    table(out / "restart.tsv", restart_probe(w, std, "1b", revised=revised))
    checks = (*extra_checks, *range(500, END, 500), END)
    fast = [r for i in checks for r in fast_windows(root, i)]
    table(out / "fast.tsv", fast + fast_windows(root, END, True))
    table(out / "flat-paired.tsv", paired(d / "flat-check", d / "final"))
    pairs, both = compare(d / "base", d / "roads")
    table(out / "paired.tsv", pairs)
    table(out / "shared.tsv", both)
    if revised:
        first_regressions(d, out, checks[:-1])
        pack(out / "development.tsv", out / "development.tsv.gz")
        (out / "development.tsv").unlink()
        pairs, both = compare(d / "old", d / "roads")
        previous = "1b-r" if residual else "1b"
        table(out / f"vs-{previous}.tsv", pairs)
        table(out / f"shared-{previous}.tsv", both)
    screens = []
    for batch in (0, *checks):
        path = d / "base" if not batch else d / "roads" if batch == END else root / f"batch-{batch:04d}/development"
        for row in read(path / "summary.tsv"):
            if row["half"] == "False":
                screens.append(dict(batch=batch, **row))
    assert len(screens) == 2*(len(checks)+1)
    table(out / "road-screen.tsv", screens)
    curves(out, d / "flat-check", revised, residual)
    for stage, folder, extra in (("1a", "base", "base-extra"), ("1b", "roads", "extra"), ("raw", "raw-roads", None)):
        shutil.copyfile(d / folder / "summary.tsv", out / f"{stage}-roads.tsv")
        pack(d / folder / "roads.tsv", out / f"{stage}-scores.tsv.gz")
        if extra:
            for name in ("turns", "slopes"):
                assert len(read(d / extra / f"{name}.tsv")) == (960 if name == "turns" else 160)
                pack(d / extra / f"{name}.tsv", out / f"{stage}-{name}.tsv.gz")
    for name in ("config.json", "elapsed.txt", "course.jsonl.gz", "first-failure.npz"):
        shutil.copyfile(root / name, out / name)
    for name in ("ema.npy", "raw.npy"):
        shutil.copyfile(final / name, out / name)
    shutil.copyfile(d / "final/summary.tsv", out / "flat.tsv")
    pack(d / "final/scores.tsv", out / "flat-scores.tsv.gz")
    pack(root / "updates.tsv", out / "updates.tsv.gz")
    for name in ("events", "parking", "scripts", "probes"):
        src = out / f"{name}.tsv"
        pack(src, out / f"{name}.tsv.gz")
        src.unlink()
    for folder in ("final", "roads"):
        for path in (d / folder).glob("ema-0-*.npz"):
            if folder == "roads" or "park_" in path.name or "M3_" in path.name:
                shutil.copyfile(path, out / path.name)
    flat = read(out / "flat.tsv")
    road = read(out / "1b-roads.tsv")
    assert len(flat) == len(road) == 4 and len(read(out / "flat-scores.tsv.gz")) == 1312
    advance = all(r["advance"] == "True" for r in flat if r["arm"] == "ema") and all(
        r["road_ok"] == "True" for r in road)
    print(END, "batches", sum(x["steps"] for x in groups), "steps", "advance", advance)
    with (out / "SHA256SUMS").open("x") as f:
        for path in sorted(out.iterdir()):
            if path.name != "SHA256SUMS":
                print(hashlib.sha256(path.read_bytes()).hexdigest(), " "+path.name, file=f)


if __name__ == "__main__":
    report(*(Path(x) for x in sys.argv[1:]))
