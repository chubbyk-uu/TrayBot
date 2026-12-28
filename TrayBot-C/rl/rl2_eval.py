"""RL-2R 全量双步长验收：800 场驾驶场（728 主清单 + 72 横坡换边）+ 189 场老回归（原 185 场 + 4 场运动档）。"""

import argparse
import csv
import gzip
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from drive_coverage import policies
from drive_run import capture, cases
from drive_suite import WEIGHTS
from rl0_chassis import run_trace
from v8_archive import save, seal
from v76tray_eval import cases as legacy_cases, evaluate as legacy_evaluate


def eval_800(drive, tray, half, workers=16):
    plan = cases(WEIGHTS / "plan.jsonl.gz")
    switch = cases(WEIGHTS / "switch.jsonl.gz")
    all_specs = plan + switch

    def one(s):
        end, d = run_trace(s, half, False, drive, tray)
        c = capture(d, end, False, half)
        step = 40 if half else 20
        dbx = np.diff(d["bx"][::step]) / 0.02
        dby = np.diff(d["by"][::step]) / 0.02
        bspd = np.hypot(dbx, dby)
        c["bspd_rms"] = round(float(np.sqrt(np.mean(bspd * bspd))), 5) if len(bspd) else 0.0
        c["bspd_peak"] = round(float(bspd.max()), 5) if len(bspd) else 0.0
        return dict(id=s["id"], group=s["group"], sport=int(s["sport"]), dt=0.5 if half else 1.0, **c)

    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(one, all_specs))
    return rows


def eval_189(drive, tray, half, workers=16):
    sub = [
        c
        for c in legacy_cases()
        if c[0].startswith(("M3/", "slalom/", "brake/", "park/", "stand/", "restart/", "road/"))
        or (c[0].startswith("manual/") and not c[1]["id"].startswith("pad"))
    ]
    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(legacy_evaluate, [(None, "ema", drive, tray, half, c) for c in sub]))
    return rows


def summarize_800(rows, label, dt):
    def stats(sub):
        live = [r for r in sub if r["end"] == "time"]
        line = [r for r in live if r["peak_mm"] <= 100.0]
        strict = [r for r in sub if not r["issues"]]
        rim = sum(r["end"] == "rim" for r in sub)
        tilt = sum(r["end"] == "tilt" for r in sub)
        off = sum(r["end"] not in ("time", "rim", "tilt") for r in sub)
        rms = float(np.mean([r["rms_mm"] for r in live])) if live else 999.0
        bspd = float(np.mean([r["bspd_rms"] for r in live])) if live else 9.9
        rsat_n = sum(r["roll_sat_ms"] > 0 for r in sub)
        rsat_max = max(r["roll_sat_ms"] for r in sub)
        rv = float(np.mean([r["raw_v_mae"] for r in live])) if live else 9.9
        rw = float(np.mean([r["raw_w_mae"] for r in live])) if live else 9.9
        return dict(
            n=len(sub), live=len(live), line=len(line), strict=len(strict),
            rim=rim, tilt=tilt, off=off, rms=round(rms, 2), bspd=round(bspd, 4),
            rsat_n=rsat_n, rsat_max=round(rsat_max, 1), raw_v=round(rv, 4), raw_w=round(rw, 4),
        )

    all_s = stats(rows)
    no_rec = stats([r for r in rows if r["group"] != "record"])
    sw_s = stats([r for r in rows if r["group"] == "switch"])
    roll_s = stats([r for r in rows if r["group"] == "roll" and r["sport"] == 1])
    motion_s = stats([r for r in rows if r["group"] == "motion"])
    print(
        f"{label:12s} {dt:5s} | ALL800 live={all_s['live']:3d} line={all_s['line']:3d} strict={all_s['strict']:3d} "
        f"(rim={all_s['rim']:2d} tilt={all_s['tilt']:2d} off={all_s['off']}) rms={all_s['rms']:5.2f} bspd={all_s['bspd']:.4f} "
        f"rsat={all_s['rsat_n']:3d}({all_s['rsat_max']:5.1f}ms) | "
        f"NO_REC795={no_rec['live']}/{no_rec['line']} | SW72={sw_s['live']}/{sw_s['line']} | "
        f"ROLL180={roll_s['live']}/{roll_s['line']} | MOT208={motion_s['live']}/{motion_s['line']}"
    )
    return dict(arm=label, dt=dt, **all_s, no_rec_live=no_rec["live"], no_rec_line=no_rec["line"],
                sw_live=sw_s["live"], sw_line=sw_s["line"], roll180_live=roll_s["live"], roll180_line=roll_s["line"])


def summarize_189(rows, label, dt):
    def cnt(grp):
        sub = [r for r in rows if r["group"] == grp]
        return sum(r["passed"] for r in sub), len(sub)

    flat_sub = [r for r in rows if r["group"] in ("M3", "slalom", "brake")]
    flat_p = sum(r["passed"] for r in flat_sub)
    park_sub = [r for r in rows if r["group"] == "park"]
    park_p = sum(r["passed"] for r in park_sub)
    park_mm = max(r["net_mm"] for r in park_sub)
    park_pit = max(r["pitch"] or 99.0 for r in park_sub)
    park_rol = max(r["roll"] or 99.0 for r in park_sub)
    stand_p, _ = cnt("stand")
    rst_p, _ = cnt("restart")
    std_p, _ = cnt("standard")
    spt_p, _ = cnt("sport")
    road_sub = [r for r in rows if r["group"] == "road"]
    road_p = sum(r["passed"] for r in road_sub)
    road_c = sum(r["end"] == "time" for r in road_sub)
    road_rms = float(np.mean([r["rms"] for r in road_sub if r["end"] == "time"]))
    print(
        f"{label:12s} {dt:5s} | LEGACY189 flat={flat_p}/69 park={park_p}/18(mm={park_mm:.2f},p={park_pit:.3f},r={park_rol:.3f}) "
        f"stand={stand_p}/24 rst={rst_p}/6 std={std_p}/20 spt={spt_p}/4 road={road_p}/48(comp={road_c},rms={road_rms:.2f}mm)"
    )
    return dict(arm=label, dt=dt, flat=flat_p, park=park_p, park_mm=round(park_mm, 2),
                park_pitch=round(park_pit, 3), park_roll=round(park_rol, 3),
                stand=stand_p, restart=rst_p, standard=std_p, sport=spt_p,
                road=road_p, road_comp=road_c, road_rms=round(road_rms, 2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--workers", type=int, default=16)
    p.add_argument("--chassis", type=Path, default=Path("reference/rl1-chassis/ema.npy"))
    p.add_argument("--tray", type=Path, default=Path("reference/rl2-tray/ema-rl2r3-0700.npy"))
    p.add_argument("--extra-tray", type=Path, default=None, help="可选对照托盘权重（如末批）")
    p.add_argument("--skip-baseline", action="store_true", help="跳过 r4+1700 基线对照")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    w_r4 = np.load(a.chassis).astype(np.float32)
    t_main = np.load(a.tray).astype(np.float32)

    arms = [(f"r4+{a.tray.stem}", w_r4, t_main, (False, True))]
    if a.extra_tray is not None:
        arms.append((f"r4+{a.extra_tray.stem}", w_r4, np.load(a.extra_tray).astype(np.float32), (False, True)))
    if not a.skip_baseline:
        t_1700 = policies()["sac"][1].astype(np.float32)
        arms.append(("r4+1700", w_r4, t_1700, (False, True)))

    sum800, sum189 = [], []
    for label, d, t, halves in arms:
        for half in halves:
            dt = "0.5ms" if half else "1.0ms"
            r8 = eval_800(d, t, half, a.workers)
            save(a.out / f"arena800_{label}_{dt}.tsv.gz", r8)
            sum800.append(summarize_800(r8, label, dt))
            r1 = eval_189(d, t, half, a.workers)
            save(a.out / f"legacy189_{label}_{dt}.tsv.gz", r1)
            sum189.append(summarize_189(r1, label, dt))
    save(a.out / "summary_800.tsv", sum800)
    save(a.out / "summary_189.tsv", sum189)


if __name__ == "__main__":
    main()
