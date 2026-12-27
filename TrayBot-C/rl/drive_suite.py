"""固定开发清单。手柄输入回放和配对短动作都保留原始档位。"""

import gzip
import hashlib
import io
import json
import random
from pathlib import Path

import numpy as np
from drive_course import DEV, approach, limits, traverse
from drive_motion import SERIES, MOVES, motion_case, roll_case
from v8_archive import read
from v76pure_sample import EMPTY, native

LOGS = Path("reference/drive-flydigi-2")
WEIGHTS = Path("reference/drive-suite")


def recorded(name):
    if name == "legacy":
        from v41_idle import stick
        cmd = stick()
        return cmd, len(cmd)*10000
    folder = LOGS if name == "standard" else LOGS / name
    data = gzip.decompress((folder / "inputs.csv.gz").read_bytes())
    if hashlib.sha256(data).hexdigest() != json.loads((folder / "metrics.json").read_text())["inputs_sha256"]:
        raise ValueError("wrong recording")
    a = np.loadtxt(io.BytesIO(data), delimiter=",", skiprows=1)
    if not np.isin(a[:, 2], [0, 6]).all() or (np.diff(a[:, 0]) < 0).any():
        raise ValueError("unexpected input event")
    duration = next(round(1e6*float(r["duration_s"])) for r in read(LOGS / "recordings.tsv")
                    if r["session"] == name and r["dt_ms"] == "1")
    a = a[a[:, 2] == 0]
    return sample(a[:, [0, 3, 4]], duration), duration


def sample(events, duration):
    # Zero until the first event. If two arrive on the same tick the latest one wins.
    idx = np.searchsorted(events[:, 0], np.arange(0, duration, 10000), side="right") - 1
    return np.ascontiguousarray(np.where(idx[:, None] >= 0, events[idx, 1:3], 0.), dtype=np.float64)


def inputs(s):
    if "record" in s:
        return recorded(s["record"])
    duration = s["seconds"] * 1000000
    events = np.array(s["knots"], dtype=np.float64)
    events[:, 0] *= 1000
    return sample(events, duration), duration


def handling(sport):
    v, w = limits(sport)
    return [[0, 0, 0], [1000, v, 0], [5000, 0, 0], [9000, 0, w], [12000, 0, -w],
            [15000, 0, 0], [18000, .8*v, 0], [22000, .8*v, .6*w],
            [24000, .8*v, -.6*w], [26000, 0, 0]]


def development():
    out = []

    def add(group, sport, lane, rank, k, seconds, pair, seed, **extra):
        case = dict(id=f"{group}/{pair}", group=group, pair=pair, sport=sport, seed=seed,
                    kind="flat" if lane is None else "arena", source="command", height=830,
                    mode="fixed_mass", speed=0., tilt=0., challenge={}, **extra)
        if lane is not None:
            case.update(spawn=lane, station_order=[rank, *[i for i in range(1, 6) if i != rank]])
        if k is not None:
            case.update(knots=k, seconds=seconds)
        out.append(case)

    for sport in (False, True):
        label = "sport" if sport else "standard"
        add("response", sport, None, 1, handling(sport), 32, label, DEV+len(out))
        for rank in (1, 2, 3):
            for side in (-1, 1):
                for task in ("middle", "shoulder"):
                    seed = DEV + len(out)
                    pair = f"{label}-{rank}-{side:+d}-{task}"
                    k, secs = approach(random.Random(seed), task, side, sport, 1.)
                    for lane, name in ((None, "flat"), (1, "slope"), (2, "cross")):
                        add(name, sport, lane, rank, k, secs, pair, seed)
                    if task == "middle":
                        straight = [k[0], k[1], k[-1]]
                        add("straight", sport, 1, rank, straight, secs, pair, seed)
            for lane in (6, 7, 8):
                if lane == 8 and rank > 1:
                    continue
                for task in ("straight", "diagonal"):
                    seed = DEV + len(out)
                    k, secs = approach(random.Random(seed), task, (-1)**(rank+lane), sport, 1.)
                    add("edge", sport, lane, rank, k, secs, f"{label}-{lane}-{rank}-{task}", seed)
            for task in ("stop", "restart"):
                seed = DEV + len(out)
                k, secs = approach(random.Random(seed), task, 1, sport, 1.)
                add("hillpark", sport, 1, rank, k, secs, f"{label}-{rank}-{task}", seed)
            for side in (-1, 1):
                seed = DEV + len(out)
                k, secs = traverse(random.Random(seed), side, sport, 1.)
                add("traverse", sport, 0, rank, k, secs, f"{label}-{rank}-{side:+d}", seed)
        for rank in (4, 5):
            for lane in (1, 6, 7):
                seed = DEV + len(out)
                task = "shoulder" if lane == 1 else "straight"
                k, secs = approach(random.Random(seed), task, (-1)**rank, sport, 1.)
                add("stress", sport, lane, rank, k, secs, f"{label}-{lane}-{rank}", seed)
    for name in ("legacy", "standard", "sport1", "sport2", "step"):
        for lane in (None, 6 if name == "step" else 0):
            add("record-flat" if lane is None else "record", name not in ("legacy", "standard"),
                lane, 1, None, None, name, 0, record=name)
    # Cross manoeuvres and surfaces. Every dedicated lane receives the
    # same command stream and seed as its flat control in this block.
    for sport in (False, True):
        for side in (-1, 1):
            for j, move in enumerate(MOVES):
                seed = DEV + len(out)
                pair = f"{int(sport)}-{side:+d}-{move}"
                for lane in range(12):
                    s = motion_case(seed, lane, sport, move, side, (-1)**j*.62,
                                    1 + j%3, (830, "fixed_mass"), False)
                    if lane == 1:
                        flat = dict(s, id=f"motion/flat/{pair}", kind="flat", lane="flat", pair=pair)
                        del flat["spawn"], flat["station_order"]
                        out.append(flat)
                    out.append(dict(s, id=f"motion/{s['lane']}/{pair}", pair=pair))
            # Paired mirror images. Compare repeated and alternating
            # supports at exactly the same entry speed, phase and spacing.
            for mm in (5, 10, 15):
                for gap in (.38, .68):
                    for move, phase, steer in (("straight", 0., 1), ("counter", -.21, 1),
                                               ("counter", .16, -1)):
                        seed = DEV + len(out)
                        pair = f"{int(sport)}-{side:+d}-{mm}-{gap}-{move}-{steer:+d}"
                        for kind in SERIES:
                            s = roll_case(seed, kind, sport, side, mm, gap, move, False,
                                          phase=phase, steer=steer)
                            out.append(dict(s, id=f"roll/{kind}/{pair}", pair=pair))
    return out


def manifest(specs=None):
    lines = []
    for s in (development() if specs is None else specs):
        cmd, duration = inputs(s)
        record = dict(s, duration_us=duration, command_sha256=hashlib.sha256(cmd.astype("<f8")).hexdigest())
        lines.append(json.dumps(record, sort_keys=True, separators=(",", ":")))
    return gzip.compress(("\n".join(lines)+"\n").encode(), mtime=0)


def trace(s, half, fixed, agent=None, *, audit=False, v22=0):
    commands, duration = inputs(s)
    drive, tray = (EMPTY, EMPTY) if agent is None else agent
    cfg = dict(s, half=half, fixed=fixed)
    cfg.pop("knots", None)
    end, data, *extra = native.drive_trace(".", json.dumps(cfg), commands, duration,
                                           agent is None, drive, EMPTY if fixed else tray, audit, v22)
    if not np.isfinite(data).all():
        raise FloatingPointError(s["id"])
    result = native.reasons[end], dict(zip(native.drive_fields, data.T, strict=True))
    if not audit:
        return result
    if not np.isfinite(extra[0]).all():
        raise FloatingPointError(s["id"])
    return *result, dict(zip(native.audit_fields, extra[0].T, strict=True))


if __name__ == "__main__":
    import sys
    Path(sys.argv[1]).write_bytes(manifest())
