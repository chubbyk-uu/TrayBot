"""V7.6-R 平地从零训练。只在确定性复测时启用输出端驻车零偏补偿。"""

import argparse
import csv
import time
from pathlib import Path

import numpy as np
import torch
import v76_native as native
from v7 import ROOT, init
from v761_eval import MODES, PARK, actor
from v761_eval import main as evaluate
from v761_train import PPO, TOTAL, D, M, S
from v761c import recovery_score

SEED = 940000000
LANES = 10


def rest_inputs():
    x = torch.zeros(10, D)
    x[:, 125] = torch.arange(10).floor_divide(2) * 0.5 - 1
    x[:, 126] = torch.arange(10) % 2
    x[:, PARK] = 1
    return x


def center(w):
    model = actor(w)
    if len(w) != len(model.export()) or not np.isfinite(w).all():
        raise ValueError("expected unmarked chassis weights")
    x = rest_inputs().double()
    bias = model(x).detach().numpy()
    rows = [
        {"height": 630 + 100 * (i // 2), "mode": MODES[i % 2], "common": u, "diff": d}
        for i, (u, d) in enumerate(bias)
    ]
    return np.append(w, np.float32(1)), rows


def score(b):
    return recovery_score(b, outward_threshold=0.36)


def factor(i):
    return float(
        np.interp(i, [1, 500, 1800, 3800, TOTAL], [1.0, 1.0, 0.30, 0.13, 0.08])
    )


class FlatPPO(PPO):
    def __init__(self):
        super().__init__()
        self.quiet = torch.ones((), device="cuda")
        self.states = rest_inputs().cuda()

    def penalty(self, x, mu):
        # Exact rest equilibrium at all ten training geometries. This cost is
        # independent of how many noisy samples succeeded in latching.
        action = 12 * torch.tanh(0.5 * self.actor(self.states))
        return 0.35 * action.square().sum(-1).mean()

    def noise_scale(self, x):
        # task=0 is assigned before reset, never inferred from a noisy action.
        return torch.where(x[:, S - 1 : S] == 0, self.quiet, 1.0)

    def inputs(self, b, i):
        self.quiet.fill_(factor(i))
        a = torch.from_numpy(b.reshape(-1, b.shape[-1])).cuda()
        mu, raw = a[:, 2 * S : M].chunk(2, -1)
        lr = np.interp(i, [1, 5000, TOTAL], [3e-4, 1.35e-4, 2.5e-5])
        return score(b), a[:, :S], a[:, S : 2 * S], mu, raw, lr


def sample(pool, i, w, sigma, rng):
    noise = rng.standard_normal((48, 128, 2), dtype="f") * sigma
    noise[:LANES] *= factor(i)
    b = pool.rollout(i, w, noise)
    task = b[..., S - 1]
    assert (task[:LANES] == 0).all() and (task[LANES:] > 0).all()
    return b


def train(out, steps, pause):
    out.mkdir()
    init(SEED)
    rng = np.random.default_rng(SEED)
    pool = native.ChassisPool(str(ROOT), SEED)
    pool.separate_parking()
    net = FlatPPO()
    ema = net.actor.export().copy()
    np.save(out / "initial.npy", ema)
    with (out / "updates.tsv").open("x") as f:
        for i in range(1, steps + 1):
            t = time.monotonic()
            sigma = net.actor.log_std.detach().exp().cpu().numpy()
            b = sample(pool, i, net.actor.export(), sigma, rng)
            t1 = time.monotonic()
            log = net.update(b, i)
            raw = net.actor.export()
            ema += (raw - ema) / 64
            m = b[..., M:]
            if not np.isfinite(list(log.values())).all():
                raise FloatingPointError(i)
            if i == 1 and (m[..., 1] > 1).any():
                j, k = np.argwhere(m[..., 1] > 1)[0]
                np.savez_compressed(out / "failure.npz", lane=j, row=b[j, : k + 1])
            row = dict(
                batch=i,
                sample_s=t1 - t,
                update_s=time.monotonic() - t1,
                episodes=(m[..., 1] > 0).sum(),
                falls=(m[..., 1] > 1).sum(),
                drive_falls=(m[LANES:, :, 1] > 1).sum(),
                latch=m[:LANES, :, 7].mean(),
                drive_latch=m[LANES:, :, 7].mean(),
                scale=factor(i),
                drive_speed=m[LANES:, :, 2].mean(),
                drive_yaw=m[LANES:, :, 3].mean(),
                **log,
            )
            if i == 1:
                writer = csv.DictWriter(
                    f, fieldnames=row, delimiter="\t", lineterminator="\n"
                )
                writer.writeheader()
            writer.writerow(row)
            if i in (1, 200) or i % 500 == 0 or i == steps:
                f.flush()
                w = raw if i <= 200 else ema
                np.save(out / f"actor-{i}.npy", w)
                print(row, flush=True)
            if pause and i == 200 and steps > 200:
                deadline = time.monotonic() + 1800
                while not (out / "continue").exists():
                    if (out / "stop").exists() or time.monotonic() > deadline:
                        return
                    time.sleep(1)
    np.save(out / "raw.npy", raw)
    np.save(out / "ema.npy", ema)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--steps", type=int, default=TOTAL)
    cli.add_argument("--pause", action="store_true")
    cli.add_argument("--evaluate", type=Path)
    a = cli.parse_args()
    if a.evaluate:
        evaluate(a.evaluate, a.out, center)
    else:
        if not 1 <= a.steps <= TOTAL:
            cli.error("1..6500 batches")
        train(a.out, a.steps, a.pause)
