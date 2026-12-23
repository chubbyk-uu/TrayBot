"""全程 PPO 续训。每一阶段重置价值网络、优化器和探索标准差。"""

import sys
import copy
from pathlib import Path
import numpy as np
import torch
import time
from torch import nn
from v7 import native, PPO, GAINS, ROOT, init, S, N, T
from v7_a import evaluate, summary, pool
from e6 import write


def reward_drive(b):
    m = b[:, :, 2 * S + 8 :]
    dt, end, ball, peak, lean, v, yaw, pos, slew, power, rim, sat, spin, tray = m[:, :, :14].transpose(
        2, 0, 1
    )
    still = (b[:, :, 152] == 0) & (b[:, :, 153] == 0)
    jitter = np.maximum(0, m[:, :, 18])
    base = (
        0.8
        + 0.55 * np.exp(-lean / 0.18**2 - spin / 2)
        + 0.95 * np.exp(-ball / 0.05**2)
        + 0.55 * np.exp(-ball / 0.012**2)
        + 0.35 * np.exp(-tray / 0.15**2)
        + 1.65 * np.exp(-v / 0.65)
        + 1.65 * np.exp(-v / 0.15)
        + 1.15 * np.exp(-yaw / 0.3)
        + 0.6 * np.exp(-pos / 0.45**2)
        + still * (0.65 * np.exp(-v / 0.035) + 0.45 * np.exp(-np.square(b[:, :, 150] * 3)))
    )
    cost = (
        0.1 * np.tanh(slew / 0.4)
        + 0.05 * sat
        + still * (0.21 * np.tanh(slew / 0.1) + 0.18 * np.tanh(jitter / 0.09))
    )
    return ((base - cost) * dt / 0.02 - 35 * (end > 1)).astype("f")


def train(z, source, seed, count, terrain=False):
    z.mkdir()
    init(seed)
    rng = np.random.default_rng(seed)
    w = np.load(source)
    agent = PPO(cruise=True, dynamic=w.size == 74653)
    size = len(agent.actor.branch)
    if w.size == agent.actor.flat().size:
        agent.actor.speed_weight.data.fill_(float(w[-1 - size]))
        agent.actor.branch.data.copy_(torch.as_tensor(w[-size:]))
        w = w[: -1 - size]
    else:
        # Unexcited command and heading columns in the stand-only checkpoint.
        w[: 256 * 160].reshape(256, 160)[:, 151:154] = 0
    assert w.size + size + 1 == agent.actor.flat().size
    nn.utils.vector_to_parameters(torch.tensor(w, device="cuda"), agent.actor.net.parameters())
    agent.anchor = copy.deepcopy(agent.actor).requires_grad_(False)
    agent.actor.log_std.data.fill_(np.log(0.35))
    agent.opt.param_groups[0]["lr"] = 8e-5
    p = native.Pool(str(ROOT), N, seed, False, True, True, GAINS)
    p.driving(str(ROOT))
    cases = np.zeros((N, 7), "f")
    dev = pool(train=False)
    logs = []
    screen = []
    start = time.monotonic()
    if terrain:
        from v7_terrain import configure
        from v5 import manifest

        banks = [p]
        roads = []
        for k in range(16):
            if k:
                b = native.Pool(str(ROOT), N, seed + k * 100000, False, True, True, GAINS)
                b.driving(str(ROOT))
                if k % 2:
                    b.changing()
                banks.append(b)
            roads.extend(configure(banks[k], seed + k * 100000 + 4, 0.25 + 0.75 * k / 15))
        manifest(z / "terrain.jsonl", roads)
    for i in range(1, count + 1):
        diff = 1.0
        if terrain:
            diff = 1.0
            p = banks[((i - 1) // 8) % min(16, 4 + i // 40)]
        noise = rng.standard_normal((N, T, 4), dtype="f") * agent.actor.std().detach().cpu().numpy()
        b = p.rollout(agent.actor.flat(), False, noise, cases, 800, diff, False)
        m = b[:, :, 2 * S + 8 :]
        metrics = agent.update(b, reward_drive(b))
        end = m[:, :, 1]
        logs.append(
            dict(
                batch=i,
                seed=seed,
                difficulty=diff,
                complete=(end == 1).sum(),
                rim=(end == 4).sum(),
                tilt=(end == 2).sum(),
                other=((end > 1) & (end != 2) & (end != 4)).sum(),
                speed=m[4 if terrain else 6 :, :, 5].mean(),
                yaw=m[4 if terrain else 6 :, :, 6].mean(),
                ball_mm=1000 * np.sqrt(m[:, :, 2].mean()),
                seconds=time.monotonic() - start,
                **metrics,
            )
        )
        if i == 1 or i % 250 == 0 or i == count:
            w = agent.actor.flat()
            np.save(z / f"actor-{i}.npy", w)
            rows = evaluate(dev, w, i)
            screen.append(summary(rows))
            recent = logs[-min(len(logs), 100) :]
            print(
                i,
                screen[-1]["passed"],
                {
                    k: round(float(np.mean([d[k] for d in recent])), 4)
                    for k in ["complete", "rim", "tilt", "speed", "yaw", "wheel", "ball_mm", "kl", "reward"]
                },
                flush=True,
            )
        failures = np.argwhere(end > 1)
        if len(failures) and not (z / "failure.npz").exists():
            j, k = failures[0]
            np.savez_compressed(z / "failure.npz", batch=i, lane=j, step=k, trace=b[j, : k + 1])
    write(z / "updates.tsv", logs)
    write(z / "screen.tsv", screen)


if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        Path(sys.argv[2]),
        int(sys.argv[3]),
        int(sys.argv[4]),
        len(sys.argv) > 5 and sys.argv[5] == "terrain",
    )
