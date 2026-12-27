"""预热后单拍动作方向复核。两组共用后续的探索随机数，不复用任何开发轨迹。"""

import argparse
from pathlib import Path

import numpy as np
import torch
from v8_stop import restore
from v8_stop_train import B, FineTune, Sampler, pack, plan, sac, save, seed


@torch.no_grad()
def paired(net, start):
    rng = np.random.default_rng(seed(start) + 34001)
    for bank in range(100, 124, 4):
        specs = [
            s
            for b in range(bank, bank + 4)
            for s in plan(start, b)
            if s["task"] in ("slope_stop", "hold")
        ]
        noise = rng.standard_normal((len(specs), 128, 4), dtype="f")
        pairs = []
        for sign in (-1, 1):
            pool = Sampler(specs)
            pool.collect(net.actor.export(), count=900)
            eps = noise.copy()
            eps[:, 0, 0] = sign
            rows, extra = sac.sample(pool, net.actor.native(), eps, B)
            z = pack(rows, extra, -1).reshape(len(specs), 128, -1)
            x = torch.as_tensor(z[:, 0], device="cuda")
            p, q = net.q(x[:, : sac.STATE], x[:, sac.A : sac.R])
            ret = z[:, :, sac.R] @ sac.GAMMA ** np.arange(128)
            valid = (z[:, 0, sac.TAG + 2] == 0) & (z[:, :, sac.R + 1] == 0).all(1)
            pairs.append((p.cpu().numpy(), q.cpu().numpy(), ret, valid))
        a, b = pairs
        for i, s in enumerate(specs):
            yield {
                "kind": s["kind"],
                "seed": s["seed"],
                "valid": int(a[3][i] and b[3][i]),
                "locked": int(z[i, 0, sac.TAG + 5]),
                "dr": b[2][i] - a[2][i],
                "dq": min(b[0][i], b[1][i]) - min(a[0][i], a[1][i]),
                "dq1": b[0][i] - a[0][i],
                "dq2": b[1][i] - a[1][i],
            }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("warm", type=Path)
    args = p.parse_args()
    net = FineTune()
    _, _, meta = restore(args.warm / "warm.pt", net, np.random.default_rng())
    rows = list(paired(net, meta["start"]))
    save(args.warm / "paired.tsv", rows)
    for group in ("uphill", "downhill", "flat"):
        for threshold in (0, 0.1):
            r = [a for a in rows if a["kind"] == group and a["valid"] and abs(a["dr"]) > threshold]
            print(group, threshold, len(r), sum(a["dr"] * a["dq"] > 0 for a in r))
