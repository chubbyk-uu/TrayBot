"""用原 SAC 第 1850 批网络和经验池测量离群样本对双 Q 梯度的影响，不更新网络。"""

import argparse
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8r
from v7 import init
from v8_course import SEED


def run(src, out):
    init(SEED)
    saved = torch.load(src, weights_only=True, map_location="cpu", mmap=True)
    assert saved["batch"] == 1850 and saved["count"] == 2_000_000
    model = sac.SAC()
    state = saved["state"]
    for name in ("actor", "q", "target"):
        getattr(model, name).load_state_dict(state[name])
    model.log_alpha.data.copy_(state["log_alpha"])
    model.b.copy_(state["bounds"])
    replay = saved["pool"].cuda()
    params = list(model.q.parameters())

    def grad(v):
        return torch.nn.utils.parameters_to_vector(torch.autograd.grad(v, params, retain_graph=True))

    torch.cuda.set_rng_state(saved["cuda"])
    stats = []
    for i in range(192):
        x = replay[torch.randint(len(replay), (1024,), device="cuda")]
        _, y, _ = model.target_loss(x, torch.randn((1, len(x), 2), device="cuda"))
        q1, q2 = model.q(x[:, : sac.STATE], x[:, sac.A : sac.R])
        mse = 0.5 * ((q1 - y).square() + (q2 - y).square())
        top = mse.topk(10).indices
        robust = sum(
            torch.nn.functional.huber_loss(q, y, delta=v8r.DELTA, reduction="none") for q in (q1, q2)
        )
        rec = []
        for loss in (mse, robust):
            g = grad(loss.mean())
            reduced = g - grad(loss[top].sum() / len(x))
            rec.extend(
                (
                    g.norm(),
                    torch.nn.functional.cosine_similarity(g, reduced, dim=0),
                    loss[top].sum() / loss.sum(),
                )
            )
        stats.append(torch.stack(rec).detach())
    data = torch.stack(stats).cpu().numpy()
    assert np.isfinite(data).all()
    np.savetxt(
        out,
        data,
        delimiter="\t",
        header="\t".join(k + "_" + s for k in ("mse", "huber") for s in ("grad", "cos", "share")),
        comments="",
    )
    print(
        "Median",
        np.median(data, axis=0),
        "clipped MSE, Huber, Huber scaled",
        (data[:, 0] > 10).sum(),
        (data[:, 3] > 10).sum(),
        (data[:, 3] * v8r.SCALE > 10).sum(),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("src", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    run(args.src, args.out)
