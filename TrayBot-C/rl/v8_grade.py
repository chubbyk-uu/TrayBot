"""同一辆车的平地、通过坡道和坡中停车。时间沿用 20 ms 拍，逐拍误差按 1 ms 累积。"""

from itertools import product

import numpy as np
from v76pure_reward import terms
from v76pure_sample import Sampler, inputs, metrics, native

DESIGNS = tuple(product(range(630, 1031, 100), ("fixed_mass", "linear_density")))


def setup(h, mode, kind="flat", **kwargs):
    spec = dict(
        seed=2_016_000_000,
        kind=kind,
        height=h,
        mode=mode,
        fixed=True,
        seconds=16,
        tilt=0.0,
        speed=1.2,
        challenge={},
    )
    spec.update(kwargs)
    return spec


def grades(half, *, small=False):
    for deck, stop, grade in product(("level", "follow"), (False, True), (6, 12, 18, 20)):
        if stop and grade > 12:
            continue
        if small and deck != "level":
            continue
        cases = []
        for i, (h, mode) in enumerate(DESIGNS):
            if small and h != 830:
                continue
            for kind in ("flat", "uphill", "downhill"):
                spec = setup(
                    h,
                    mode,
                    kind,
                    seed=2_016_000_000 + i,
                    half=half,
                    seconds=40 if stop else 16,
                    grade=grade,
                    deck=deck,
                    follow=float(deck == "follow"),
                    start=7.8 if stop else 2.4,
                    length=3.6 if stop else 7.0,
                )
                cases.append(spec)
        yield cases


def rollout(specs, drive):
    pool = Sampler(specs)
    n = int(50 * specs[0]["seconds"])
    pieces = [pool.collect(drive, count=min(500, n - i)) for i in range(0, n, 500)]
    return np.concatenate(pieces, axis=1)


def first(a):
    i = np.flatnonzero(a)
    return int(i[0]) if i.size else None


def grade_row(spec, data):
    m = metrics(data)
    x = inputs(data)["chassis"]
    n = len(data)
    t = np.arange(n) * 0.02
    r = terms(m)
    flat = spec["kind"] == "flat"
    hit = (m["contact_l"] > 0) & (m["contact_r"] > 0)
    if flat:
        hit = (m["x"] >= spec["start"]) & (m["x"] < spec["start"] + spec["length"])
    touch = (m["front"] > 0) if not flat else hit
    entry = first(touch)
    # Use both wheel centers on the constant grade, excluding the two 0.6 m easements.
    stable = (
        hit
        & (m["x"] >= spec["start"] + 0.6)
        & (m["x"] < spec["start"] + spec["length"] - 0.6)
        & (abs(m["ref_v"] - spec["speed"]) < 0.001)
    )
    signed = m["v"].astype(float) - spec["speed"]
    bias = np.empty(n)
    value = 0.0
    for j, e in enumerate(0.4 * x[:, 118].astype(float)):
        value = min(0.20, max(-0.20, 0.99 * value + 0.02 * min(0.4, max(-0.4, e))))
        bias[j] = value
    gain = -np.expm1(-25 * (m["ref_v"] ** 2 + m["ref_w"] ** 2))
    visible = 0.1 * x[:, 128]
    np.testing.assert_allclose(visible, gain * bias, atol=3.0e-6)
    row = {k: spec[k] for k in ("half", "deck", "height", "mode", "kind", "grade", "seconds", "seed")}
    end = int(m["end"][-1])
    row.update(
        end=native.reasons[end],
        survived=n * 0.02 - 0.02 + float(m["dt"][-1]),
        entry_s=None if entry is None else entry * 0.02,
        reach=int(entry is not None),
        stable_s=0.0,
    )

    def summarize(prefix, select):
        def avg(a):
            return float(a[select].mean()) if select.any() else None

        for key, vector in (
            ("speed", m["v"]),
            ("cmd", m["raw_v"]),
            ("ref", m["ref_v"]),
            ("signed", signed),
            ("mae", abs(signed)),
            ("ref_mae", m["ev"]),
            ("pitch_deg", np.degrees(m["pitch"])),
            ("torque", m["wheel_peak"]),
            ("sat", m["sat"]),
            ("slip", abs(m["slip"])),
            ("bias", bias),
            ("visible", visible),
            ("v_reward", r["speed"]),
            ("park_reward", r["park"]),
        ):
            row[prefix + "_" + key] = avg(vector)

    zero = np.zeros(n, dtype=bool)
    a = t - entry * 0.02 if entry is not None else np.zeros(n)
    summarize("before", (a >= -0.500001) & (a < 0.0) if entry is not None and entry >= 25 else zero)
    summarize("entry", (a >= 0) & (a < 0.499999) if entry is not None and n - entry >= 25 else zero)
    mid = (a >= 0.499999) & stable
    row["stable_s"] = mid.sum() * 0.02
    summarize("mid", mid)
    # Do not mistake the initial wait for braking. Times refer to the beginning of the hold.
    driving = np.maximum.accumulate(m["raw_v"] != 0)
    release = driving & (m["raw_v"] == 0)
    stopped = release & (abs(m["v"]) < 0.02) & (abs(m["yaw"]) < 0.03)
    latched = release & (m["parked"] > 0.5)
    for k, mask in (
        ("release", release),
        ("ref0", release & (m["ref_v"] == 0)),
        ("still", stopped),
        ("lock", latched),
    ):
        i = first(mask)
        row[k + "_s"] = None if i is None else (i + int(k == "still")) * 0.02
    lock = first(latched)

    def dist(i):
        return float(np.hypot(m["x"][-1] - m["x"][i], m["y"][-1] - m["y"][i]) * 1000)

    at40 = n == 2000 and end == 1
    z = t >= 16.0
    row.update(
        zone16=int(hit[799]) if n >= 800 else None,
        zone40=int(hit[-1]) if at40 else None,
        late_on_s=float(0.02 * hit[z].sum()) if z.any() else None,
        distance_mm=dist(799) if at40 else None,
        locked_mm=dist(max(0, lock - 1)) if at40 and lock is not None else None,
        locked_final=int(latched[-1]) if at40 else None,
        hidden_sliding_s=float(0.02 * ((gain < 0.001) & release & ~stopped).sum()),
    )
    summarize("late", z)
    return row


def panel(w, half, *, small=False):
    for specs in grades(half, small=small):
        for spec, data in zip(specs, rollout(specs, w), strict=True):
            yield grade_row(spec, data[metrics(data)["episode"] == 0])
