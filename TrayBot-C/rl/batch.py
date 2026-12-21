"""D250 随机路况和批量整局采样。策略的唯一输入是 Batch.obs。"""
import json
import random
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import traybot_rl as native

ROOT = Path(__file__).resolve().parents[1]
KINDS = ("flat", "step", "groove", "pit", "uphill", "downhill",
         "wave", "rough", "route", "step", "groove", "flat")


@dataclass(frozen=True)
class Policy:
    weights: np.ndarray
    mirror: bool = False
    rate_weighted: bool = False

    @classmethod
    def load(cls, path):
        data = np.load(path, allow_pickle=False)
        if isinstance(data, np.ndarray):
            return cls(data)
        with data:
            schema = data["schema"].item()
            if schema not in (1, 2):
                raise ValueError("unknown policy schema")
            return cls(data["weights"], bool(data["mirror"].item()),
                       schema == 2 and bool(data["rate_weighted"].item()))

    def save(self, path):
        np.savez(path, schema=2, weights=self.weights, mirror=self.mirror, rate_weighted=self.rate_weighted)


def scenarios(split, seed, count, *, start=0, difficulty=1.):
    """按编号生成独立工况，批次如何分组不影响采样。"""
    stream = {"train": 100000, "dev": 400000, "test": 700000}[split]
    if not 0 <= difficulty <= 1 or count < 1 or start < 0 or start + count > 300000:
        raise ValueError("invalid scenario range")
    cases = []
    for i in range(start, start + count):
        rng = random.Random(f"traybot-v3/{split}/{seed}/{i}")
        kind = KINDS[i % len(KINDS)]

        def draw(low, high):
            return round(rng.uniform(low, high), 5)

        speed = draw(1.0, 1.4 + difficulty * 1.55)
        # Separate ranges for the native sensor streams, independent of worker order.
        s = dict(kind=kind, speed=speed, seed=stream + (seed * 997 + i) % 300000)
        if kind in ("step", "groove", "pit"):
            s.update(side=rng.choice(["left", "right", "both"]),
                     sharp=kind != "pit" and rng.random() < .5,
                     length=draw(.12, .38),
                     mm=draw(6, 14 + difficulty * dict(step=36, groove=56, pit=65)[kind]))
        elif kind in ("rough", "route"):
            s.update(length=draw(4.2, 6.), mm=draw(5, 12 + 15 * difficulty), grade=draw(4, 9 + 10 * difficulty))
        elif kind == "wave":
            s.update(length=draw(1., 2.5), mm=draw(8, 30 + 34 * difficulty))
        elif kind == "flat":
            s.update(yaw=rng.choice([-1, 1]) * draw(.1, .55))
        else:
            s.update(length=draw(2.4, 4.), grade=draw(4, 10 + 17 * difficulty))
        if kind != "flat":
            s["start"] = round(speed * draw(1.55, 2.35), 5)
        if rng.random() < .75:
            s.update(height=rng.randint(670, 990), mode=rng.choice(["fixed_mass", "linear_density"]),
                     latency_ms=draw(3., 9.), drop=draw(0., .08), jitter_us=rng.randrange(3000),
                     lag_ms=draw(0., 2.5))
            s["challenge"] = dict(payload_kg=draw(0., .8), wheel_mu=draw(.62, 1.05), ball_mu=draw(.35, .9))
        if kind == "flat" and i % len(KINDS) == 11:
            s.setdefault("challenge", {}).update(push_x_Ns=draw(-4., 4.), push_y_Ns=draw(-3., 3.))
        cases.append(s)
    return cases


class Batch:
    def __init__(self, cases, weights=None, *, jobs=1, noise=None, record=False):
        baseline = weights is None
        if baseline:
            weights = np.zeros(native.parameters, dtype=np.float32)
        policy = weights if isinstance(weights, Policy) else Policy(weights)
        data, raw, *trace = native.rollout(str(ROOT), json.dumps(cases, allow_nan=False), policy.weights,
                                          noise, jobs, baseline, record, policy.mirror, policy.rate_weighted)
        self.trace = trace[0] if record else None
        self.metrics = json.loads(raw)
        self.obs, self.mean, self.raw, self.delta, self.cost = np.split(
            data, [native.inputs + i for i in (0, 4, 8, 12)], axis=2)
        lengths = np.array([m["decisions"] for m in self.metrics])
        self.mask = np.arange(native.samples)[None, :] < lengths[:, None]
        self.failed = np.array([m["terminated"] for m in self.metrics])
        self.duration = sum(m["duration_s"] for m in self.metrics)

    def validate(self):
        for i, m in enumerate(self.metrics):
            if not m["valid"] or m["end"] == "numeric":
                raise RuntimeError(f"invalid simulation {i}: {m['end']}")
        if not np.isfinite(self.cost).all():
            raise RuntimeError("non-finite simulation cost")
