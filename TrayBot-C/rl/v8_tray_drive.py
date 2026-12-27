"""用同一条飞智输入复核坡道。运动档实录另接五秒零指令，只用于诊断。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import save, seal, sha
from v8_stop import parent
from v76tray_eval import cases, simulate


def first(mask):
    hits = np.flatnonzero(mask)
    return int(hits[0]) if len(hits) else None


def review(job):
    drive, path, half, cond = job
    tray = np.load(path)
    common = {"model": path.stem, "half": half, "sha256": sha(path)}
    flat, _ = simulate(drive, tray, half, cond["manual/pad"])
    m, arena = simulate(drive, tray, half, cond["manual/pad-arena"])
    # Post-step rows at 1 ms, even for the half-step run.
    radius = 1000 * np.linalg.norm(arena[:, 2:4], axis=1)
    slip = first((arena[14000:, 8] > 0) & (arena[14000:, 6] < 0))
    i = slip + 14000 if slip is not None else None
    over = first(radius > 100)
    slope = {
        **common,
        "end": m["end"],
        "duration_ms": round(1000 * m["duration_s"], 1),
        "flat_peak_mm": flat["ball_peak_mm"],
        "arena_peak_mm": m["ball_peak_mm"],
        "first100_ms": over + 1 if over is not None else None,
        "reverse_ms": i + 1 if i is not None else None,
        "x_m": arena[i, 10] if i is not None else None,
        "y_m": arena[i, 11] if i is not None else None,
        "ref_mps": arena[i, 8] if i is not None else None,
        "locked_14_18s_ms": int(arena[14000:18000, 25].sum()),
        "end_ball_x_mm": 1000 * arena[-1, 2],
        "end_ball_y_mm": 1000 * arena[-1, 3],
    }
    name, spec, cmd = cond["manual/sport-log"]
    original, x = simulate(drive, tray, half, (name, spec, cmd))
    extended = np.vstack([cmd, np.zeros((500, 2))])
    end, y = simulate(drive, tray, half, (name, spec, extended))
    np.testing.assert_array_equal(x, y[: len(x)])
    release = int(10 * (np.flatnonzero(cmd.any(axis=1))[-1] + 1))
    stopped = first((y[release:, 8:10] == 0).all(axis=1))
    locked = first(y[release:, 25])
    sport = {
        **common,
        "end": original["end"],
        "duration_ms": round(1000 * original["duration_s"], 1),
        "release_ms": release,
        "ref_last_mps": np.abs(x[-1000:, 8]).mean() if original["end"] == "time" else None,
        "stop_mps": np.abs(x[-1000:, 6]).mean() if original["end"] == "time" else None,
        "ref_zero_ms": release + stopped if stopped is not None else None,
        "lock_ms": release + locked if locked is not None else None,
        "extended_end": end["end"],
        "extended_last_mps": np.abs(y[-1000:, 6]).mean() if end["end"] == "time" else None,
        "original_peak_mm": original["ball_peak_mm"],
    }
    return slope, sport


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("models", nargs="+", type=Path)
    a = p.parse_args()
    a.out.mkdir()
    cond = {c[0]: c for c in cases() if c[0].startswith("manual/")}
    np.testing.assert_array_equal(cond["manual/pad"][2], cond["manual/pad-arena"][2])
    drive = parent(8050)
    with ThreadPoolExecutor(8) as pool:
        rows = list(
            pool.map(review, [(drive, f, h, cond) for f in a.models for h in (False, True)])
        )
    save(a.out / "arena.tsv", [r[0] for r in rows])
    save(a.out / "sport.tsv", [r[1] for r in rows])
    seal(a.out)


if __name__ == "__main__":
    main()
