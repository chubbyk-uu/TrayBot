"""分离两个 Actor、Critic 和事后指标。采样器不接收外挂控制配置。"""

import json

import numpy as np
import v76pure_native as native

STATE = native.state
FIELDS = list(native.fields)
CHASSIS = (134 + 1) * 256 + 257 * 128 + 129 * 2
STOP_CHASSIS = CHASSIS + 3 * 256 + 1
TRAY = (200 + 1) * 256 + 257 * 128 + 129 * 2
SPLIT_TRAY = 2 * TRAY
ROAD = (134 + 1) * 128 + 129 * 64 + 65 * 2
EMPTY = np.empty(0, dtype=np.float32)
TRAY_PARK_FLOOR = native.tray_park_floor
TRAY_PARK_SCALE = native.tray_park_scale


def validate_drive(w):
    if (w.shape not in ((CHASSIS,), (CHASSIS + ROAD,))
            or w.dtype != np.float32 or not np.isfinite(w).all()):
        raise ValueError("expected raw or residual chassis network")


def inputs(rows):
    k = STATE * 2
    a = k + 200
    return {
        "chassis": rows[..., :134],
        "tray": rows[..., k:a],
        "state": rows[..., :STATE],
        "following": rows[..., STATE:k],
        "mean": rows[..., a : a + 4],
        "action": rows[..., a + 4 : a + 8],
        "wheel": rows[..., a + 8 : a + 10],
        "target": rows[..., a + 10 : a + 14],
    }


def metrics(rows):
    return {name: rows[..., i - len(FIELDS)] for i, name in enumerate(FIELDS)}


class Sampler:
    def __init__(self, specs, root="."):
        self.native = native.Pool(str(root), json.dumps(specs, allow_nan=False))
        self.fixed = specs[0]["fixed"]
        self.n = len(specs)

    def collect(self, drive, tray=EMPTY, noise=None, count=128, *, bank_end=False):
        if noise is None:
            noise = np.zeros((self.n, count, 4), np.float32)
        if self.fixed and np.any(noise[..., 2:]):
            raise ValueError("fixed ball has no learned tray actions")
        rows = self.native.rollout(drive, tray, noise)
        return truncate(rows, bank_end)

    def adaptive(self, drive, normal, std, *, bank_end=False):
        """Independent N(0,1) draws. Return the exact pre-action scale and behavior std."""
        rows, stats = self.native.adaptive(drive, normal, std)
        factors = np.ones_like(normal)
        factors[..., :2] = stats[..., :1]
        sigma = np.zeros_like(normal)
        sigma[..., :2] = stats[..., 1:]
        return truncate(rows, bank_end), factors, sigma

    def adaptive_tray(self, drive, tray, normal, std, *, bank_end=False,
                      scale=TRAY_PARK_SCALE, floor=TRAY_PARK_FLOOR):
        """Fixed chassis. Draw tray noise using the last latch and current measurements."""
        if self.fixed:
            raise ValueError("adaptive tray requires a free ball")
        rows, stats = self.native.adaptive_sample(drive, tray, normal, std, scale, floor)
        factors = np.ones_like(normal, dtype=np.float32)
        factors[..., 2:] = stats[..., :1]
        sigma = np.zeros_like(factors)
        sigma[..., 2:] = stats[..., 1:]
        return truncate(rows, bank_end), factors, sigma

    def split_tray(self, drive, tray, normal, drive_std, park_std, *, bank_end=False):
        """Fixed chassis. Draw tray noise from independent drive/park stds matched to tray[199]."""
        if self.fixed:
            raise ValueError("split tray requires a free ball")
        rows, stats = self.native.split_sample(drive, tray, normal, drive_std, park_std)
        parked = stats[..., 0] > 0.5
        sigma = np.zeros_like(normal, dtype=np.float32)
        sigma[..., 2:] = stats[..., 1:]
        return truncate(rows, bank_end), parked, sigma


def truncate(rows, bank_end):
    if bank_end:
        # Bootstrap from the previous scene before ending its trajectory.
        end = metrics(rows)["end"][:, -1]
        end[end == 0] = 1
    return rows


def exploration_scale(specs, wheel=1 / 16, tray=1.0):
    """Keep the lane assignment fixed, including braking and restart transitions."""
    if not (0 < wheel <= 1 and 0 < tray <= 1):
        raise ValueError("positive exploration scale required")
    factors = np.ones((len(specs), 1, 4), dtype=np.float32)
    for i, spec in enumerate(specs):
        if spec["group"] == "park" and spec["task"] != "restart":
            factors[i, 0] = [wheel, wheel, tray, tray]
    return factors


def exploration_std(actor, scale, *, wheels, park_floor=0.010, tray_park_floor=None):
    """Use for sampling and both likelihoods. Only pass active heads.

    Store the lane factors with the batch, never the effective old/new ratio.
    Recompute after each update so a learned sigma can cross the floor.
    """
    base = actor.log_std.clamp(max=0).maximum(actor.floor).exp()
    sigma = base * scale
    if wheels:
        sigma = sigma.clamp_min(park_floor).where(scale < 1, sigma)
    elif tray_park_floor is not None:
        # The parking floor must never increase the unscaled driving noise.
        sigma = sigma.clamp_min(tray_park_floor).minimum(base).where(scale < 1, sigma)
    return sigma
