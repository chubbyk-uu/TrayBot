"""双头预热。验证集整局隔离，所有终点是真实终止或 16 秒完赛。"""

import sys, json, time
from pathlib import Path
import numpy as np
import torch
from e6 import write, check
from v5 import Batch
from v5_net import init, Critic, tensor
from v5_reward import critic_input, rewards, discount


def load(root, name, device):
    b = Batch(json.loads((root / (name + ".json")).read_text()), np.load(root / (name + ".npy")), None, 100)
    y = discount(rewards(b))[b.valid]
    return b, tensor(critic_input(b.data)[b.valid], device), tensor(y, device)


def report(b, y, p, epoch):
    rows = []
    index = np.nonzero(b.valid)[0]
    for name in ("all", "step", "groove", "grip", "push", "regular", "load", "terminal"):
        mask = np.array(
            [
                r["end"] != "time" if name == "terminal" else name == "all" or r["id"].startswith(name)
                for r in b.rows
            ]
        )
        for j, head in enumerate(("task", "risk")):
            a = y[mask[index], j]
            d = p[mask[index], j] - a
            rows.append(
                dict(
                    epoch=epoch,
                    group=name,
                    head=head,
                    n=mask.sum(),
                    mc_ev=1 - d.var() / a.var() if a.var() > 1e-8 else None,
                    bias=d.mean(),
                    rmse=np.sqrt((d * d).mean()),
                    target=a.mean(),
                    sd=a.std(),
                )
            )
    return rows


def warm(root, out):
    start = time.monotonic()
    out.mkdir()
    dev = init(74000000)
    _, x, y = load(root, "warm", dev)
    b, v, t = load(root, "check", dev)
    net = Critic().to(dev)
    opt = torch.optim.AdamW(net.parameters(), lr=0.001, fused=dev == "cuda")
    rows = []
    for epoch in range(1, 31):
        if epoch in (16, 25):
            opt.param_groups[0]["lr"] *= 0.33
        for idx in torch.randperm(len(x), device=dev).split(4096):
            loss = net.loss(x[idx], y[idx])
            opt.zero_grad(set_to_none=True)
            loss.sum().backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
        if epoch % 5 == 0:
            with torch.no_grad():
                p = torch.cat([net(z) for z in v.split(8192)]).cpu().numpy()
            rows.extend(report(b, t.cpu().numpy(), p, epoch))
    write(out / "value.tsv", rows)
    torch.save(net.state_dict(), out / "critic.pt")
    print(dev, len(x), len(v), time.monotonic() - start)
    for row in rows[-16:]:
        if row["group"] in ("all", "step", "groove", "grip", "terminal"):
            print(row["group"], row["head"], round(row["mc_ev"], 3), round(row["bias"], 3))
            check(row["mc_ev"] > 0 and abs(row["bias"]) < row["sd"], row)


if __name__ == "__main__":
    warm(*map(Path, sys.argv[1:]))
