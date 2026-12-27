"""用独立的成对 RL 轨迹预热双 Q 的局部动作差。主训练仍是均匀回放的三步 SAC。"""

import argparse
import time
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F
from v8_stop import restore
from v8_stop_probe import paired
from v8_stop_train import FineTune, init, sac, save, snapshot


def difference(q, x, y):
    return [
        b - a
        for a, b in zip(
            q(x[:, : sac.STATE], x[:, sac.A :]), q(y[:, : sac.STATE], y[:, sac.A :]), strict=True
        )
    ]


def fit(path):
    init(4)
    net = FineTune()
    rng = np.random.default_rng()
    replay, ema, meta = restore(path / "warm.pt", net, rng)
    data = np.load(path / "q_pairs.npz")
    x, y, dr = [
        torch.as_tensor(data[k], device="cuda", dtype=torch.float32) for k in ("x", "y", "dr")
    ]
    train = np.flatnonzero(data["valid"] & (np.arange(len(x)) < int(data["test_at"])))
    valid = np.flatnonzero(data["valid"] & (np.arange(len(x)) >= int(data["test_at"])))
    assert not set(data["seeds"][train]) & set(data["seeds"][valid])
    j = torch.tensor(train, device="cuda")
    logs = []
    t = time.monotonic()
    net.lr[1] = 6e-5
    for i in range(1501):
        if i % 250 == 0:
            with torch.no_grad():
                d1, d2 = difference(net.q, x, y)
                for name, idx in (("fit", train), ("check", valid)):
                    q = (d1[idx] + d2[idx]) * 0.5
                    r = dr[idx]
                    logs.append(
                        {
                            "group": name,
                            "step": i,
                            "n": len(idx),
                            "agree": int((q * r > 0).sum()),
                            "strong": int(((q * r > 0) & (r.abs() > 0.1)).sum()),
                            "total": int((r.abs() > 0.1).sum()),
                            "mae": (q - r).abs().mean().item(),
                            "qabs": q.abs().mean().item(),
                            "corr": torch.corrcoef(torch.stack([q, r]))[0, 1].item(),
                        }
                    )
        if i == 1500:
            break
        b = replay.draw(512)
        eps = torch.randn((net.draws, 512, 2), device="cuda")
        z, target, _ = net.target_loss(b, eps)
        opt = net.optim[1]
        opt.zero_grad(set_to_none=True)
        q1, q2 = net.q(z[:, : sac.STATE], z[:, sac.A : sac.R])
        subset = j[torch.randint(len(j), (128,), device="cuda")]
        du = difference(net.q, x[subset], y[subset])
        # Pair differences have much smaller units than Bellman residuals.
        loss = net.loss(q1, q2, target) + sum(F.smooth_l1_loss(d, dr[subset], beta=0.1) for d in du)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(net.params[1], 10.0, error_if_nonfinite=True)
        opt.step()
        with torch.no_grad():
            torch._foreach_lerp_(list(net.target.parameters()), net.params[1], sac.TAU)
    np.testing.assert_array_equal(net.actor.export(), ema)
    save(path / "q-direction.tsv", logs)
    meta["paired_s"] = time.monotonic() - t
    snapshot(path / "ready.pt", net, replay, ema, rng, **meta)
    save(path / "after.tsv", list(paired(net, meta["start"])))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    fit(parser.parse_args().out)
