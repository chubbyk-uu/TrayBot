"""1c 固定球底盘。沿用 1b 物理、动作、状态、采样和 PPO 预算。"""

import argparse
from pathlib import Path

import numpy as np
import torch
from e6 import REF
from v761_eval import PARK
from v761_train import D, M, S
from v761b_course import BUDGET, course
from v761b_train import RoadPPO, run

BASE = REF / "rl-v76/1b/actor.npy"
SEED = 860000000


def recovery_course(bank, seed=SEED):
    plan = course(bank, seed)
    rng = np.random.default_rng(plan[0]["seed"] + 137)
    u = rng.uniform
    # Keep both grades and all mixed-road lanes. Reassign two of four pits
    # to single-wheel edges and one of two waves to sustained climbs.
    pits = [s for s in plan if s.get("kind") == "pit"]
    for s, kind in zip(pits[:2], ("step", "groove"), strict=True):
        s.update(kind=kind, sharp=True, mm=u(7, 22 if kind == "step" else 46))
    hill = next(s for s in plan if s.get("kind") == "wave")
    hill.update(kind="uphill")
    edges = [s for s in plan if s.get("kind") in ("step", "groove")]
    both = int(rng.integers(len(edges)))
    for i, s in enumerate(edges):
        s["side"] = "both" if i == both else rng.choice(["left", "right"])
        s["active_deck"] = i != both
        s["steps"] = 800 if i % 4 == 0 else 400
    for s in plan[:26]:
        if s["kind"] == "uphill":
            s.update(grade=u(8, 17), speed=u(0.8, 2.4))
            if u() < 0.6:
                s.setdefault("challenge", {})["payload_kg"] = u(0.2, 3.8)
        if s["kind"] == "route":
            s["challenge"]["payload_kg"] = u(0.6, 4.0)
    for i, s in enumerate(plan[26:36]):
        # 8 longitudinal, 2 lateral. Randomize sign, amplitude, onset and
        # speed independently of the command-linked and random tray motion.
        axis = "x" if i < 8 else "y"
        amp = u(0.6, 2.2) if i < 2 else u(2.0, 5.0)
        s.update(
            challenge={f"push_{axis}_Ns": (-1 if (i + bank) % 2 else 1) * amp},
            speed=u(0.9, 3.0),
            steps=360 if i < 8 else 800,
        )
    return plan


def recovery_score(b, *, outward_threshold=0.26):
    m = b[..., M:]
    e = m[..., 2]
    road = m[..., 11] == 4

    def loss(z, width):
        return 1 - 1 / (1 + (z / width) ** 2)

    # Same maximum per-step reward as 1b. Keep the steering and path terms.
    speed = (
        0.43 * np.exp(-e / 0.12)
        + 0.27 * np.exp(-e / 0.55)
        + 0.27 * np.exp(-e / 1.8)
        + road * 0.32 * np.exp(-e / 0.55)
        - 0.32 * np.tanh(e / 1.25)
    )
    # Reduce soft costs smoothly for large errors. No bonus for saturating.
    release = loss(e, 0.45)
    attitude = 0.28 * loss(m[..., 5], 0.32) * (1 - 0.35 * release)
    drive = (0.12 * loss(m[..., 8], 0.25) + 0.06 * loss(m[..., 9], 0.20)) * (
        1 - 0.65 * release
    )
    # Penalize inclination growing outwards, and leaning into an overshoot
    # on a steady command. Do not reward acceleration by growing the error.
    pitch = b[..., S + D + 2] * 0.15
    future = pitch + 0.12 * b[..., S + 1]
    outward = np.maximum(abs(future) - np.maximum(abs(pitch), outward_threshold), 0)
    growing = np.maximum(np.sign(future) * (m[..., 12] - m[..., 14]), 0)
    steady = 1 / (1 + (b[..., S + 116] / 0.35) ** 2)
    risk = 0.12 * loss(outward, 0.12) + 0.16 * steady * loss(growing, 0.30) * loss(
        future, 0.15
    )
    remain = (
        0.48 * (1 - loss(m[..., 3], 0.18))
        + 0.18 * (1 - loss(m[..., 4], 0.12))
        + 0.18 * road * (1 - loss(m[..., 4], 0.24))
        + 0.35 * m[..., 7] * (1 - loss(m[..., 6], 0.01))
    )
    r = 0.70 + speed + remain - attitude - drive - risk
    return (np.maximum(r, 0.02) * (m[..., 0] / 0.02) - 11 * (m[..., 1] > 1)).astype("f")


class RecoveryPPO(RoadPPO):
    base = BASE
    seed = SEED
    warm_seed = 880000000
    probe_seed = 900000000
    draw = staticmethod(recovery_course)
    score = staticmethod(recovery_score)
    upper = 318
    std = (0.045, 0.065)
    rates = (1.0e-4, 6.0e-5, 1.5e-5)

    def penalty(self, x, mu):
        change = 12 * (
            torch.tanh(mu * 0.5) - torch.tanh(0.5 * self.reference(x[:, :D]))
        )
        return 0.35 * (x[:, PARK] * change.square().sum(-1)).mean()


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--steps", type=int, default=BUDGET)
    cli.add_argument("--pause", action="store_true")
    args = cli.parse_args()
    if not 50 <= args.steps <= BUDGET:
        cli.error("50..2000 batches")
    run(args.out, args.steps, args.pause, RecoveryPPO)
