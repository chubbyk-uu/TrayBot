"""测原生预测、全物理采样及一次 GPU 更新，随机策略只用于计时。"""

import sys
import os
from pathlib import Path
import time
import numpy as np
import torch
from v7 import init, pool, Policy, PPO, N, T
from e6 import write


def bench(z):
    init(139000000)
    runs = []
    cpus = os.sched_getaffinity(0)
    for deep in (False, True):
        policy = Policy(deep)
        w = policy.flat()
        solo = pool(1)
        os.sched_setaffinity(0, {min(cpus)})
        try:
            x = solo.rollout(w, deep, np.zeros((1, 1600, 4), "f"), np.zeros((1, 7), "f"), 500, 1, False)
        finally:
            os.sched_setaffinity(0, cpus)
        group = pool()
        rng = np.random.default_rng(139000000)
        cases = np.zeros((N, 7), "f")
        noise = rng.normal(0, 0.6, (N, T, 4)).astype("f")

        def sample():
            return group.rollout(w, deep, noise, cases, 500, 1, False)

        sample()
        start = time.monotonic()
        for _ in range(6):
            sample()
        sample_rate = 6 * N * T / (time.monotonic() - start)
        runs.append(
            dict(
                deep=deep,
                parameters=len(w),
                cpu=min(cpus),
                p50=np.median(x[:, :, -1]),
                p99=np.percentile(x[:, :, -1], 99),
                steps_s=sample_rate,
            )
        )
    write(z / "bench.tsv", runs)
    print(runs, flush=True)
    init(139000000)
    agent = PPO()
    b = pool().rollout(agent.actor.flat(), False, noise, cases, 500, 1, False)
    torch.manual_seed(5)
    metrics = agent.update(b)
    assert agent.graph is not None
    init(139000000)
    eager = PPO(graph=False)
    torch.manual_seed(5)
    eager.update(b)
    error = abs(agent.actor.flat() - eager.actor.flat()).max()
    print("graph delta", error, flush=True)
    assert error < 1e-5
    batch = pool()
    start = time.monotonic()
    for _ in range(8):
        noise = rng.standard_normal((N, T, 4), dtype="f") * agent.actor.std().detach().cpu().numpy()
        data = batch.rollout(agent.actor.flat(), False, noise, cases, 500, 1, False)
        metrics = agent.update(data)
    write(
        z / "gpu.tsv",
        [
            dict(
                device=torch.cuda.get_device_name(),
                error=error,
                steps_s=8 * N * T / (time.monotonic() - start),
                **metrics,
            )
        ],
    )
    print("graph OK")


if __name__ == "__main__":
    bench(Path(sys.argv[1]))
