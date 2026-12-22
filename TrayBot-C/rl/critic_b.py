"""E4-B 在同一组新局上比较旧 Critic 和新回报的价值预测。"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F
from bc_eval import table
from e0 import new_run_target, ROOT
from value_v4 import Value, setup, stats
from value_check import restore
from returns_v4 import discount
from reward_b import GAMMA, RISK


def read(folder, split):
    files = sorted(folder.glob(split + "-??.npz"))
    assert len(files) == (16 if split == "bcheck" else 60)

    def load(path):
        with np.load(path) as data:
            return [data[k] for k in ("x", "g", "y", "group", "remaining")]

    x, g, y, group, left = [np.concatenate(a) for a in zip(*(load(f) for f in files), strict=True)]
    cases = [
        r
        for r in map(json.loads, (folder / "episodes.jsonl").read_text().splitlines())
        if r["split"] == split
    ]
    end = np.array([i["end"] != "time" for i in cases])[group]
    kinds = np.array([i["spec"]["kind"] for i in cases])[group]
    return torch.from_numpy(x).cuda(), g, y, group, left, end, kinds


def components(data):
    _, g, _, _, remaining, early, _ = data
    # Two separately discounted objectives. End penalties only belong to the risk head.
    return np.column_stack(
        (g + early * 50 * GAMMA ** (remaining - 1), -50 * early * RISK ** (remaining - 1))
    ).astype("f")


class Dual(Value):
    def __init__(self):
        super().__init__("A")
        self.net[-1] = torch.nn.Linear(256, 2)
        self.net[-1].bias.data[1] = -5.0

    def forward(self, x):
        m = 0.5 * (self.net(x) + self.net(self.reflect(x)))
        return torch.stack((2 * m[..., 0], -50 * torch.sigmoid(m[..., 1])), dim=-1)


def restore_dual(path):
    net = Dual()
    net.load_state_dict(torch.load(path, map_location="cpu", weights_only=True)["net"])
    return net.cuda()


@torch.no_grad()
def evaluate(net, data, tag, old=False):
    x, g, y, group, left, early, kind = data
    v = torch.cat([net(t) for t in x.split(8192)]).cpu().numpy()
    target = y if old else components(data).sum(1)
    if not old:
        raw = v
        v = v.sum(1)
    masks = dict(
        all=np.ones(len(v), bool), complete=~early, early=early, step=kind == "step", groove=kind == "groove"
    )
    for n in (40, 100, 200):
        masks[f"early_{n * 5}ms"] = early & (left <= n)
    rows = [
        dict(model=tag, group=k, episodes=len(np.unique(group[m])), **stats(target[m], v[m]))
        for k, m in masks.items()
    ]
    return rows, None if old else raw


def lambda_check(data, v):
    x, g, y, group, left, early, kind = data
    rows = []
    goals = components(data)
    bounds = np.flatnonzero(left == 1) + 1
    for lam in (0.98, 0.99):
        samples = []
        for err in np.split(goals - v, bounds[:-1]):
            channels = []
            for col, gamma in enumerate((GAMMA, RISK)):
                delta = err[:, col] - gamma * np.r_[err[1:, col], 0.0]
                channels.append(discount(delta, gamma * lam))
            samples.append(sum(channels))
        a = np.concatenate(samples)
        for name, m in (("all", left > 0), ("early", early), ("complete", ~early), ("step", kind == "step")):
            rows.append(
                dict(
                    lam=lam,
                    group=name,
                    adv_std=a[m].std(),
                    p99=np.quantile(abs(a[m]), 0.99),
                    target_rmse=np.sqrt(np.mean(np.square(((goals - v).sum(1) - a)[m]))),
                )
            )
    return rows


def run(folder, out):
    out.mkdir(parents=True)
    setup()
    valid = read(folder, "bcheck")
    train = read(folder, "bvalue")
    x, g, _, _, _, early, _ = train
    rows, _ = evaluate(restore(ROOT / "reference/rl-e3/A.pt"), valid, "E3", True)
    torch.manual_seed(1500100)
    net = Dual().cuda()
    opt = torch.optim.AdamW(net.parameters(), lr=0.001, fused=True)
    target = torch.from_numpy(components(train)).cuda()
    gen = torch.Generator(device="cuda").manual_seed(1500101)
    for epoch in range(1, 25):
        for j in torch.randperm(len(g), device="cuda", generator=gen).split(2048):
            opt.zero_grad(set_to_none=True)
            err = net(x[j]) - target[j]
            loss = (
                F.smooth_l1_loss(err[:, 0], torch.zeros_like(err[:, 0]), beta=0.5)
                + err[:, 1].square().mean() / 25
            )
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0, error_if_nonfinite=True)
            opt.step()
        if epoch in (4, 8, 16, 24):
            scores, v = evaluate(net, valid, f"A-{epoch}")
            rows += scores
    torch.save(dict(variant=net.variant, net=net.state_dict()), out / "A.pt")
    table(out / "value.tsv", rows)
    table(out / "lambda.tsv", lambda_check(valid, v))
    for r in rows:
        if r["model"] in ("E3", "A-24") and r["group"] in ("all", "complete", "step", "early", "early_200ms"):
            print(*(r[k] for k in ("model", "group", "episodes", "mc_ev", "bias", "mae")))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.data, a.out)
