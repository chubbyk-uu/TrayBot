"""用独立于训练和开发的道路预热双头 Critic，记录整局折扣回报解释方差。"""

from pathlib import Path
import sys
import time
import numpy as np
import torch
from e6 import write, check
from v5_net import init, tensor
from v61 import plan, run
from v61_net import Actor, Value, value_input, explore
from v61_reward import rewards, gamma
from v5_reward import discount


def data(hz, base, n, actor):
    rows = []
    for j in range(n):
        s = base + j * 24
        noise, _, _ = explore(24, hz, s + 100000)
        b = run(plan(s), hz, actor.flat(), noise)
        x = value_input(b.data)
        y = discount(rewards(b), gamma(hz))
        for k, r in enumerate(b.rows):
            count = r["decisions"]
            rows.append((x[k, :count], y[k, :count], r["id"].split("/")[0], r["end"]))
    return rows


def metrics(rows, net, d):
    groups = []
    with torch.no_grad():
        out = net(tensor(np.concatenate([r[0] for r in rows]), d)).cpu().numpy()
    parts = np.split(out, np.cumsum([len(r[0]) for r in rows])[:-1])
    for name in ("all", "drive", "regular", "step", "groove", "rough", "early"):
        pairs = [
            (r[1], p)
            for r, p in zip(rows, parts, strict=True)
            if name == "all" or r[2] == name or name == "early" and r[3] != "time"
        ]
        if not pairs:
            continue
        y, p = map(np.concatenate, zip(*pairs))
        row = dict(group=name, n=len(pairs))
        for k, head in enumerate(("task", "risk")):
            diff = p[:, k] - y[:, k]
            variance = y[:, k].var()
            row[head + "_ev"] = 1 - diff.var() / variance if variance > 1e-6 else None
            row[head + "_bias"] = diff.mean()
            row[head + "_rmse"] = np.sqrt((diff**2).mean())
        groups.append(row)
    return groups


def warm(out, hz):
    start = time.monotonic()
    d = init(122000000)
    actor = Actor(hz)
    net = Value().to(d)
    opt = torch.optim.Adam(net.parameters(), lr=0.001, fused=d == "cuda")
    rows = data(hz, 122010000, 16, actor)
    test = data(hz, 122020000, 4, actor)
    x, y = [tensor(np.concatenate([r[k] for r in rows]), d) for k in (0, 1)]
    history = []
    for epoch in range(33):
        if epoch % 8 == 0:
            history.extend([dict(epoch=epoch, **r) for r in metrics(test, net, d)])
            if epoch == 32:
                break
        if epoch == 24:
            opt.param_groups[0]["lr"] = 0.00025
        for idx in torch.randperm(len(x), device=d).split(8192):
            loss = net.loss(x[idx], y[idx]).sum()
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
    write(out / f"warm{hz}.tsv", history)
    final = next(r for r in history if r["epoch"] == 32 and r["group"] == "all")
    print(hz, d, len(x), time.monotonic() - start, final, flush=True)
    check(final["task_ev"] > 0 and final["risk_ev"] > 0, "价值网络没有学到有效预测")
    torch.save(net.state_dict(), out / f"critic{hz}.pt")


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir()
    for hz in (50, 100):
        warm(out, hz)
