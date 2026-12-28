"""双轴 25° 驾驶对照。逐物理拍核对原始指令，缓存共同存活窗口，不重放未触发的角度分支。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from math import degrees
from pathlib import Path

import numpy as np

from drive_mechanisms import first
from drive_v22 import COMMON, capture, jobs, rounded, trace, verdict
from v8_archive import read, save

BASE = 1984
FAST = BASE | 32
REF = Path("reference/drive-v22-limit/driving.tsv.gz")


def episode(case, mask, cache):
    s, ref = case
    half = ref["dt"] == "0.5"
    hz = 2000 if half else 1000
    end, d, a = trace(s, half, False, audit=True, v22=mask)
    row = {key: ref[key] for key in ("id", "group", "sport", "dt")}
    row.update(v22=mask, command_sha256=s["command_sha256"], **capture(d, end, False, half))
    row.update(verdict(row))
    for k in ("p", "r"):
        row["joint_"+k+"_deg"] = np.degrees(abs(d["g"+k]).max())
        row["goal_"+k+"_deg"] = np.degrees(abs(d["goal_"+k]).max())
        assert row["goal_"+k+"_deg"] <= 25.000001
    assert not a["impact_guard"].any()
    q = a["qp_status"][::5]
    row.update(solved=(q == 2).sum(), missing=(q == 3).sum(), failed=(q >= 4).sum(),
               limited_ms=10*a["limited"][::5].sum())
    angle = (a["edge_p"][::5] + a["edge_r"][::5]) > 0
    other = (a["edge_ball"][::5] + a["edge_speed"][::5] + a["braking"][::5] > 0) | (
        (a["ir_ok"][::5] == 0) & (a["t_us"][::5] > 50000))
    row["angle_ms"] = 10*angle.sum()
    row["only_ms"] = 10*(angle & ~other).sum()
    if mask in (BASE, FAST):
        assert np.array_equal(angle | other, a["limited"][::5] > 0)
    if mask & 8192:
        # Joint positions are available at the previous physics step end. Rates
        # in drive_fields are sampled at the beginning of the current step.
        ahead = np.zeros(len(q), dtype=bool)
        for key, axis in (("p", "edge_p"), ("r", "edge_r")):
            angle_k = np.r_[0., d["g"+key][:-1]][::hz//100]
            rate = d["rate_"+key][::hz//100]
            assert np.array_equal(abs(angle_k) > np.radians(19.), a[axis][::5] > 0)
            ahead |= abs(angle_k) + .08*np.where(angle_k*rate > 0, abs(rate), 0.) > np.radians(23.75)
        angle = ahead
    elif mask & 16384:
        angle = np.maximum(*[abs(np.r_[0., d["g"+k][:-1]][::hz//100])
                             for k in ("p", "r")]) > np.radians(23.75)
    if mask & ~2047:
        brake = other | (angle & (not (mask & 4096)))
        pause = other | (angle & (not (mask & 2048))) | (a["ir_ok"][::5] == 0)
        assert np.array_equal(brake, a["limited"][::5] > 0)
        assert np.array_equal(pause, q == 3)
        row["angle_ms"] = 10*angle.sum()
        row["only_ms"] = 10*(angle & ~other).sum()
    k = hz//50
    row["by_speed_mps"] = 50*abs(d["by"][k:]-d["by"][:-k]).max()
    np.save(cache, np.stack([d[key] for key in COMMON]))
    return rounded(row)


def path(out, row, mask):
    return out/str(mask)/(row["id"].replace("/", "_")+"-"+row["dt"]+".npy")


def unchanged(row, mask):
    # Upper bound the projected angle on each axis. A margin allows for the
    # 7-decimal storage of the peaks. If unsure, simulate the whole trajectory.
    if int(row["angle_ms"]):
        return False
    if mask & 8192:
        return all(float(row["joint_"+k+"_deg"]) + .08*degrees(float(row[axis+"_rate"]))
                   < 23.7499 for k, axis in (("p", "pitch"), ("r", "roll")))
    return True


def simulate(out, masks, workers):
    cases = jobs(("full",), ())
    assert len(cases) == 1600
    ref = {(r["id"], r["dt"]):r for r in read(REF) if int(r["v22"]) == BASE}
    for mask in masks:
        (out/str(mask)).mkdir(parents=True)
    previous = {}
    for mask in masks:
        if mask & ~2047:
            parent = mask & 2047
            assert parent in (BASE, FAST)
            if parent not in previous:
                previous[parent] = {(r["id"], r["dt"]): r
                                    for r in read(out/str(parent)/"scores.tsv.gz")}
    def run(job):
        case, mask = job
        if mask & ~2047:
            parent = mask & 2047
            r = previous[parent][case[1]["id"], case[1]["dt"]]
            assert r["command_sha256"] == case[0]["command_sha256"]
            if unchanged(r, mask):
                return dict(r, v22=mask, reused=parent)
        row = episode(case, mask, path(out, case[1], mask))
        if mask == BASE:
            old = ref[row["id"], row["dt"]]
            for k in old:
                assert str(row[k]) == old[k], (row["id"], k, row[k], old[k])
        return row
    tasks = [(case, mask) for case in cases for mask in masks]
    tasks.sort(key=lambda pair: -pair[0][0]["duration_us"])
    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(run, tasks))
    for mask in masks:
        save(out/str(mask)/"scores.tsv.gz", [r for r in rows if r["v22"] == mask])
    print(len(rows), "episodes,", sum("reused" in r for r in rows), "identical by construction")



def window(d, hz, count):
    """球速取盘面坐标 20 ms 后向差分。径向分量按区间中点的位置投影。"""
    x, y = d["bx"][:count], d["by"][:count]
    r = np.hypot(x, y)
    lag = hz//50
    vx, vy = (x[lag:]-x[:-lag])*50, (y[lag:]-y[:-lag])*50
    speed = np.hypot(vx, vy)
    mx, my = x[lag:]+x[:-lag], y[lag:]+y[:-lag]
    radial = (mx*vx+my*vy)/np.maximum(1.e-10, np.hypot(mx, my))
    return dict(rms_mm=1000*np.sqrt(np.mean(r*r)), peak_mm=1000*r.max(),
                speed_rms=np.sqrt(np.mean(speed**2)), speed_max=speed.max(),
                out_max=radial.max(initial=0.), lateral_max=abs(vy).max(),
                raw_v_mae=abs(d["v"][:count]-d["raw_v"][:count]).mean(),
                raw_w_mae=abs(d["yaw"][:count]-d["raw_w"][:count]).mean())


def load(out, row):
    f = path(out, row, row.get("reused") or row["v22"])
    return dict(zip(COMMON, np.load(f, mmap_mode="r"), strict=True))


def paired(out, left, right):
    assert (left["id"], left["dt"], left["command_sha256"]) == (
        right["id"], right["dt"], right["command_sha256"])
    a = load(out, left)
    b = load(out, right)
    n = min(len(a["v"]), len(b["v"]))
    hz = 2000 if left["dt"] == "0.5" else 1000
    for k in ("raw_v", "raw_w", "ref_v", "ref_w"):
        if not np.array_equal(a[k][:n], b[k][:n]):
            raise ValueError((left["id"], k))
    pair = dict(id=left["id"], dt=left["dt"], group=left["group"], sport=left["sport"],
                base=left["v22"], trial=right["v22"], common_s=n/hz,
                gap_m=np.hypot(a["x"][n-1]-b["x"][n-1], a["y"][n-1]-b["y"][n-1]))
    for k in ("live", "line", "strict"):
        pair[k] = int(right[k])-int(left[k])
        pair["both_"+k] = int(left[k])*int(right[k])
    for side, r, data in (("a", left, a), ("b", right, b)):
        pair[side+"_end"] = r["end"]
        pair[side+"_seconds"] = r["seconds"]
        pair[side+"_peak"] = r["peak_mm"]
        pair.update({side+"_"+k: v for k, v in window(data, hz, n).items()})
    return rounded(pair)


def summary(scores, pairs):
    for dt in ("1.0", "0.5"):
        for group in ("all", "standard", "sport", "switch", "roll", "record", "record-flat"):
            def selected(row):
                if group in ("standard", "sport"):
                    return row["sport"] == str(int(group == "sport"))
                return group == "all" or group == row["group"]
            batch = [r for r in scores if r["dt"] == dt and selected(r)]
            ps = [p for p in pairs if p["dt"] == dt and selected(p)]
            assert len(batch) == len(ps) > 0
            row = dict(dt=dt, group=group, base=ps[0]["base"], trial=ps[0]["trial"], n=len(batch))
            for k in ("live", "line", "strict"):
                row[k] = sum(int(r[k]) for r in batch)
                row[k+"_won"] = sum(p[k] > 0 for p in ps)
                row[k+"_lost"] = sum(p[k] < 0 for p in ps)
            for reason in ("rim", "tilt", "off_map", "ground"):
                row[reason] = sum(r["end"] == reason for r in batch)
            for k in ("limited_ms", "solved", "missing", "failed"):
                row[k] = sum(int(float(r[k])) for r in batch)
            for k in ("joint_p_deg", "joint_r_deg"):
                row[k] = max(float(r[k]) for r in batch)
            for tag, subset in (("common", ps), ("live", [p for p in ps if p["both_live"]]),
                                ("pass", [p for p in ps if p["both_strict"]])):
                row[tag+"_n"] = len(subset)
                if subset:
                    for side in ("a", "b"):
                        for k in ("rms_mm", "peak_mm", "speed_rms", "speed_max", "out_max",
                                  "lateral_max", "raw_v_mae", "raw_w_mae"):
                            row[tag+"_"+side+"_"+k] = np.mean([p[side+"_"+k] for p in subset])
            yield rounded(row)


def response(out, row):
    # 按既有跟手专项取 2 ms 末值，持续 50 ms 达标才计入。
    data = load(out, row)
    stride = 4 if row["dt"] == "0.5" else 2
    v = data["v"][stride-1::stride]
    yaw = data["yaw"][stride-1::stride]

    def delay(condition, start):
        hit = first(condition[:start+1500], start, 25)
        return "" if hit is None else 2*(hit-start+1)
    return dict(id=row["id"], v22=row["v22"], dt=row["dt"], start_ms=delay(v >= 1., 500),
                stop_ms=delay(abs(v) <= .05, 2500), yaw_ms=delay(yaw <= 0., 12000))


def compare(out, dest, base, masks):
    dest.mkdir(parents=True)
    original = read(out/str(base)/"scores.tsv.gz")
    old = {(r["id"],r["dt"]):r for r in original}
    assert len(old) == len(original) == 1600
    scores, pairs, reports = list(original), [], []
    for mask in masks:
        rows = read(out/str(mask)/"scores.tsv.gz")
        assert {(r["id"], r["dt"]) for r in rows} == set(old) and len(rows) == len(old)
        trials = [paired(out, old[r["id"], r["dt"]], r) for r in rows]
        scores.extend(rows)
        pairs.extend(trials)
        reports.extend(summary(rows, trials))
    if any("reused" in r for r in scores):
        # Store the exception rows. Other cases already exist in the profile table.
        replayed = [r for r in scores if r["v22"] != str(base) and not r.get("reused")]
        keys = {(r["id"], r["dt"], r["v22"]) for r in replayed}
        save(dest/"recomputed.tsv.gz", replayed)
        save(dest/"paired.tsv.gz", [p for p in pairs if (p["id"], p["dt"], p["trial"]) in keys])
    else:
        save(dest/"response.tsv", [response(out, r) for r in scores if r["group"] == "response"])
        save(dest/"scores.tsv.gz", scores)
        save(dest/"paired.tsv.gz", pairs)
    save(dest/"summary.tsv", reports)
    save(dest/"changes.tsv", [p for p in pairs if p["a_end"] != p["b_end"]])
    print(len(pairs), "paired")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("masks", nargs="+", type=int)
    parser.add_argument("--workers", type=int, default=20)
    parser.add_argument("--compare", type=Path, help="只汇总已有结果，首个编号作基线")
    args = parser.parse_args()
    if args.compare:
        compare(args.out, args.compare, args.masks[0], args.masks[1:])
    else:
        simulate(args.out, args.masks, args.workers)
