"""V3-C 采样。仅训练任务可用 7 秒时长，正式评分走原生 16 秒工况。"""
from dataclasses import dataclass
import json

import numpy as np

from batch import KINDS, ROOT, native, scenarios

SIZE, HIDDEN, PRIV = native.c_sizes
INPUTS = native.c_inputs
CHANNELS = native.c_channels
CAPS = (2., 2., .5, .5)


@dataclass(frozen=True)
class PolicyC:
    weights: np.ndarray
    hz: int = 100
    caps: tuple = CAPS
    trim: bool = False

    def save(self, path):
        np.savez(path, schema=3, weights=self.weights, hz=self.hz, caps=self.caps, trim=self.trim)

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as f:
            if f["schema"].item() != 3:
                raise ValueError("expected a V3-C policy")
            return cls(f["weights"], f["hz"].item(), tuple(f["caps"]), bool(f["trim"].item()))


class Sample:
    def __init__(self, cases, policy=None, *, jobs=1, noise=None, record=False, short=False,
                 scale=1., gate=False, reuse_forward=False):
        p = policy or PolicyC(np.zeros(SIZE, np.float32))
        self.hz = p.hz
        data, raw, self.trace = native.rollout_c(
            str(ROOT), json.dumps(cases, allow_nan=False), p.weights, noise, jobs, policy is None,
            record, self.hz, short, p.trim, p.caps, scale, gate, reuse_forward)
        self.metrics = json.loads(raw)
        end = INPUTS + PRIV
        (self.obs, self.priv, self.mean, self.raw, self.delta, self.delivered2, self.cost) = np.split(
            data, [INPUTS, end, end+4, end+8, end+12, end+16], axis=2)
        lengths = np.array([m["decisions"] for m in self.metrics])
        self.mask = np.arange(data.shape[1])[None, :] < lengths[:, None]
        self.failed = np.array([m["terminated"] for m in self.metrics])
        self.duration = sum(m["duration_s"] for m in self.metrics)
        self._data = data

    def validate(self):
        if not np.isfinite(self._data).all():
            raise RuntimeError("nonfinite C sample")
        for i, m in enumerate(self.metrics):
            if not m["valid"] or m["end"] == "numeric":
                raise RuntimeError(f"invalid simulation {i}: {m['end']}")

    def wheel_correction(self, index):
        """实发轮矩相对同状态下未加残差的均方积分。路段标记仅在整局结束后用于统计。"""
        dt = self.cost[index, :, 8].astype(float)
        active = self.cost[index, :, 10] > 0
        energy = self.delivered2[index, :, :2].mean(-1) * dt
        windows = {"all": self.mask[index]}
        if active.any():
            windows.update(before=~np.maximum.accumulate(active), obstacle=active)
        return {key: dict(seconds=float(dt[m].sum()), nm2_s=float(energy[m].sum()))
                for key, m in windows.items()}

    def stats(self, enabled=slice(None)):
        def rms(x):
            return float(np.sqrt(np.mean(x[self.mask] ** 2)))
        return dict(mean_rms=rms(self.mean[..., enabled]), noise_rms=rms((self.raw-self.mean)[..., enabled]),
                    wheel_request_rms=rms(self.delta[:, :, :2]), tray_request_rms=rms(self.delta[:, :, 2:]),
                    delivered_rms=float(np.sqrt(self.delivered2[self.mask][:, enabled].mean())),
                    wheel_rms=float(np.sqrt(self.delivered2[:, :, :2][self.mask].mean())),
                    gimbal_rms=float(np.sqrt(self.delivered2[:, :, 2:][self.mask].mean())),
                    obstacle_fraction=float(self.cost[:, :, 10][self.mask].mean()),
                    terminated=int(self.failed.sum()), steps=int(self.mask.sum()))


def curriculum(seed, start, count, difficulty=.9):
    # Nine of every twelve scenes are obstacles, the remaining three cycle
    # through turn, grade and wave tasks. Select independently of episode success.
    hard = ("step", "groove", "pit", "rough", "route")
    easy = ("flat", "uphill", "downhill", "wave")
    out = []
    for index in range(start, start + count):
        if index % 4 == 3:
            kind = easy[(index // 4) % len(easy)]
        else:
            kind = hard[(index - index // 4) % len(hard)]
        # Reuse the same scenario generator. Assign a separate native sensor
        # seed per episode even when the terrain type repeats.
        s = scenarios("train", seed + index, 1, start=KINDS.index(kind), difficulty=difficulty)[0]
        s["seed"] = 100000 + (seed * 997 + index) % 300000
        out.append(s)
    return out
