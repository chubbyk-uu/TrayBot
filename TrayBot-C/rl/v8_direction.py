"""在相同坡道、时刻和随机扰动下，对比共模动作的 Q 排序与实测折扣回报。"""

import argparse
import csv
from pathlib import Path

import numpy as np
import torch
import v8_course
import v8_sac as sac
import v8r
from v7 import init
from v8_grade import Sampler, grades, inputs, metrics
from v76pure_reward import score


def paired(x, repeats):
    return (x[1::2] - x[::2]).reshape(-1, repeats)


@torch.no_grad()
def probe(cases, at, net, w, use_ema):
    # 先走均值轨迹，再对第一拍共模动作加减一个标准差。两路共享后续噪声。
    repeats = 1 if use_ema else 16
    n = len(cases)
    specs = [c for c in cases for _ in range(2 * repeats)]
    eps = np.zeros((len(specs), 400, 4), dtype="f")
    if not use_ema:
        z = np.random.default_rng(v8_course.SEED).standard_normal((n, repeats // 2, 401, 4), dtype="f")
        eps[:] = np.stack((z, -z), axis=2).reshape(-1, 401, 4).repeat(2, axis=0)[:, :400]
    eps[:, 0] = 0
    eps[::2, 0, 0], eps[1::2, 0, 0] = -1, 1
    parts, starts = [], []
    for j in range(0, len(specs), 48):
        pool = Sampler(specs[j : j + 48])
        prefix = pool.collect(w[0], count=at)
        starts.append((metrics(prefix)["end"] == 0).all(1))
        del prefix
        parts.append(sac.sample(pool, w, eps[j : j + 48], net.b.numpy()))
    rows, extra = (np.concatenate(group) for group in zip(*parts))
    x, m = inputs(rows), metrics(rows)
    ok = np.concatenate(starts)
    live = (m["episode"] == 0) & ok[:, None]
    assert np.array_equal(x["state"][::2, 0], x["state"][1::2, 0])
    s = torch.from_numpy(x["state"])
    u = torch.from_numpy(x["action"][..., :2])
    a = (0.5 * u).tanh()
    q = torch.minimum(*net.q(s[:, 0], a[:, 0])).numpy()
    r = score(rows).copy()
    if not use_ema:
        lp = sac.log_prob(u, torch.from_numpy(x["mean"][..., :2]), torch.from_numpy(extra[..., 2:]).log())
        g = torch.from_numpy(extra[..., 0])
        cost = net.entropy_cost(g, lp)
        r[:, 1:] -= cost[:, 1:].numpy()
    ret = np.cumsum(r * live * (sac.GAMMA ** np.arange(400)), axis=1)
    result = {"q": q}
    for k in (1, 2, 3):
        tq = torch.minimum(*net.target(s[:, k], a[:, k])).numpy()
        tail = tq if use_ema else tq - cost[:, k].numpy()
        result["boot" + str(k)] = ret[:, k - 1] + sac.GAMMA**k * tail * live[:, k]
    result["mix"] = 0.1 * result["boot1"] + 0.09 * result["boot2"] + 0.81 * result["boot3"]
    for k in (16, 64, 128, 400):
        result["r" + str(k)] = ret[:, k - 1]
    for i, c in enumerate(cases):
        first = i * repeats * 2
        sub = slice(first, first + repeats * 2)
        row = {
            "policy": "ema" if use_ema else "raw",
            "degree": c["grade"],
            "height": c["height"],
            "mode": c["mode"],
            "t": at * 0.02,
            "valid": int(ok[first]),
            "failed": int(((m["end"][sub] > 1) & live[sub]).sum()),
            "std": float(extra[first, 0, 2]),
            "v0": float(m["v"][first, 0]),
        }
        for key, value in result.items():
            delta = paired(value, repeats)[i]
            row[key] = float(delta.mean()) if ok[first] else None
        row["se"] = (
            float(delta.reshape(-1, 2).mean(1).std(ddof=1) / np.sqrt(repeats / 2))
            if ok[first] and repeats > 1
            else None
        )
        yield row


def load(src, snapshot=None):
    init(v8_course.SEED)
    state = torch.load(snapshot or src / "optimizer.pt", weights_only=True, map_location="cpu")
    net = v8r.SAC(device="cpu") if state["log_alpha"].ndim else sac.SAC(device="cpu")
    for k in ("actor", "q", "target"):
        getattr(net, k).load_state_dict(state[k])
    with torch.no_grad():
        net.log_alpha.copy_(state["log_alpha"])
    net.b.copy_(state["bounds"])
    raw, spread = net.actor.native()
    np.testing.assert_array_equal(raw, np.load(src / "raw.npy"))
    return net, raw, spread


def run(src, out, snapshot=None):
    net, raw, spread = load(src, snapshot)
    ema = np.load(src / "ema.npy")
    writer = None
    with out.open("x") as fp:
        for group in grades(False):
            c = group[0]
            if c["deck"] != "level" or c["seconds"] != 16 or c["grade"] not in (6, 12, 20):
                continue
            cases = [s for s in group if s["kind"] == "downhill"]
            for mode, w in [("raw", raw), ("ema", ema)]:
                rows = []
                for start in (300, 330, 360, 390):
                    rows.extend(probe(cases, start, net, (w, spread), mode == "ema"))
                if writer is None:
                    writer = csv.DictWriter(fp, list(rows[0]), delimiter="\t", lineterminator="\n")
                    writer.writeheader()
                writer.writerows(rows)
                fp.flush()
                valid = [r for r in rows if r["valid"]]
                same = {k: sum(r[k] * r["r400"] > 0 for r in valid) for k in ("q", "boot1", "mix")}
                print(
                    mode, c["grade"], len(valid), "failed", sum(r["failed"] for r in rows), same, flush=True
                )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("src", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--snapshot", type=Path, help="归档的原始策略、温度与双 Q")
    args = p.parse_args()
    run(args.src, args.out, args.snapshot)
