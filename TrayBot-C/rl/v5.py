"""V5 原生调节接口。全程 16 s，Actor 与特权观测分开存放。"""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import numpy as np

from e6 import ROOT, native, check, normalize

CAPS = np.array([0.5, 0.03, 0.03])
ACTOR = 48
PRIV = 40
ACTION = ACTOR + PRIV


@dataclass
class Batch:
    rows: list
    data: np.ndarray
    trace: np.ndarray
    hz: int

    @property
    def valid(self):
        return np.arange(self.data.shape[1]) < np.array([r["decisions"] for r in self.rows])[:, None]

    def frames(self, i):
        return self.trace[i, : self.rows[i]["counts"]["physics"]]


def rollout(
    cases,
    mode="native",
    hz=100,
    weights=None,
    sigma=0.0,
    rho=0.0,
    seed=0,
    block_ms=200,
    record=False,
    jobs=24,
    stand=False,
    seconds=16,
):
    check(hz in (25, 50, 100) and block_ms * hz % 1000 == 0, "时钟不匹配")
    period = block_ms * hz // 1000
    specs = []
    for c in cases:
        s = c["spec"].copy()
        extra = {k: s.pop(k) for k in ("test_bias", "test_ms", "test_duration", "phase_ms") if k in s}
        check(mode == "pulse" or not (extra.keys() - {"phase_ms"}), "测试偏置不能进入策略")
        specs.append(normalize(dict(c, spec=s)) | extra)
    rng = np.random.default_rng(seed)
    n, t = len(cases), seconds * hz
    noise = np.zeros((n, t, 15), "f")
    if sigma:
        noise[:, :, :3] = rng.standard_normal((n, t, 3), dtype="f")
        if rho:
            noise[:, :, 3:] = rng.standard_normal((n, (t + period - 1) // period, 12), dtype="f").repeat(
                period, 1
            )[:, :t]
    if weights is None:
        weights = np.zeros(native.high_size, "f")
    raw, data, trace = native.high(
        str(ROOT),
        json.dumps(specs, allow_nan=False),
        hz,
        mode,
        weights,
        noise,
        sigma,
        rho,
        jobs,
        record,
        stand,
        seconds,
    )
    rows = json.loads(raw)
    check(np.isfinite(data).all(), "非有限采样")
    for c, r in zip(cases, rows, strict=True):
        check(r["valid"] and r["end"] != "numeric", (c["id"], r["end"]))
        r["id"] = c["id"]
    return Batch(rows, data, trace, hz)


def hard():
    cases = []
    for side in ("left", "right"):
        for kind, mm in [("step", 10), ("groove", 48)]:
            cases.append(
                dict(
                    kind=kind,
                    mm=mm,
                    side=side,
                    sharp=True,
                    length=0.22 if kind == "groove" else 0.24,
                    start=6.0,
                )
            )
    for axis in "xy":
        for sign in (-1, 1):
            cases.append(dict(kind="flat", challenge={f"push_{axis}_Ns": sign * 4.8}))
    cases.append(dict(kind="rough", speed=1.15, mm=10, challenge=dict(wheel_mu=0.1)))
    return [
        dict(id=f"probe/{i}", spec=dict(dict(seed=70100000 + i, speed=3.0), **s)) for i, s in enumerate(cases)
    ]


def manifest(file, cases):
    Path(file).write_text("".join(json.dumps(c, sort_keys=True) + "\n" for c in cases))


def digest(x):
    return hashlib.sha256(x.tobytes()).hexdigest()


def batches(plan, n=24):
    for i in range(0, len(plan), n):
        yield plan[i : i + n]
