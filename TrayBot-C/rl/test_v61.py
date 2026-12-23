"""V6.1 因果观测、保持、镜像、旧策略零改动和连续驾驶同源检查。"""

import numpy as np
import torch
from e6 import check, load_plan, FIELDS
from v61 import plan, run, pd, commands, visible
from v61_net import Actor, explore, ratio_log
from v6 import run as prior
from manual import run as replay


def verify(hz, half):
    group = [dict(c, spec=dict(c["spec"], half=half)) for c in load_plan()[::11]]
    actor = Actor(hz)
    b = run(group, hz, actor.flat(), record=True)
    old = prior(group, hz, pd(hz), record=True)
    for i, r in enumerate(b.rows):
        orig = old.frames(i)
        x = b.frames(i)
        check(all(r[k] == old.rows[i][k] for k in FIELDS), r["id"])
        check(
            np.array_equal(x[:, :22], orig[:, :22]) and np.array_equal(x[:, 30:], orig[:, 35:39]),
            "执行不一致",
        )
    actor.net[-1].weight.normal_(0, 0.002)
    noise, delta, std = explore(len(group), hz, 28)
    b = run(group, hz, actor.flat(), noise, record=True)
    a = b.data[b.valid]
    x = torch.tensor(visible(a))
    a[:, 48:88] = 99.0
    check(np.array_equal(visible(a), x.numpy()), "真值泄漏")
    z = torch.tensor(a)
    m = actor(x)
    check(
        (m - z[:, 88:92]).abs().max() < 2e-5
        and torch.allclose(actor(x[:, actor.perm] * actor.sign), m * actor.flip, atol=1e-6),
        "导出或镜像",
    )
    check((actor.action(x, z[:, 92:96]) - z[:, 96:100]).abs().max() < 2e-5, "动作")
    check(not actor.action(torch.zeros(1, 104), torch.ones(1, 4)).any(), "静止约束")
    u, y = z[:, 88:92], z[:, 92:96]
    loc, s = torch.tensor(delta[b.valid]), torch.tensor(std)
    check(not ratio_log(u, u, y, loc, s).any(), "旧似然")
    ref = lambda q: torch.distributions.Normal(q + loc, s).log_prob(y).sum(-1)
    check(
        torch.allclose(ratio_log(m + 0.002, u, y, loc, s), ref(m + 0.002) - ref(u), atol=1e-5), "条件似然"
    )
    for i in range(len(group)):
        f = b.frames(i)[:: 1 + half]
        for t in range(10, len(f), 1000 // hz):
            if f[t, 26]:
                check(
                    np.allclose(
                        f[t, 22:26], b.data[i, (t - 10) // (1000 // hz), 96:100] * [0.35, 0.08, 0.16, 0.16]
                    ),
                    "延迟",
                )
        h = visible(b.data[i, : b.rows[i]["decisions"]])
        lag = hz * 16 // 100
        check(np.array_equal(h[lag:, 96:100], h[:-lag, 19:23]), "历史")
    drive = plan(121000000)[:2]
    drive = [dict(c, spec=dict(c["spec"], half=half)) for c in drive]
    new = run(drive, hz, actor.flat(), record=True)
    for i, c in enumerate(drive):
        spec = dict(id=c["id"], seed=c["spec"]["seed"], sport=c["sport"], arena=False)
        m, f, _ = replay(spec, (f"v61-{hz}", actor.flat()), half, commands(c), enhanced=True)
        check(np.array_equal(new.frames(i)[:: 1 + half, 5:9], f[:, 14:18]), "手柄与训练执行不同")
        # E6 records beginning-of-interval speed. The replay samples the
        # last physics step of each millisecond. Integrate both half ticks.
        speed = np.r_[new.frames(i)[1:, 1], f[-1, 6]]
        check(np.array_equal(speed[half :: 1 + half], f[:, 6]), "回放速度")
        ref = f[:, 8].repeat(1 + half)[: len(speed)]
        check(
            abs(new.data[i, :, 101].sum() - np.abs(speed - ref).sum() * 0.001 / (1 + half)) < 1e-4,
            "驾驶评分",
        )
    print(hz, half, "OK")


if __name__ == "__main__":
    torch.set_num_threads(1)
    torch.manual_seed(21)
    with torch.no_grad():
        for hz in (50, 100):
            for half in (False, True):
                verify(hz, half)
