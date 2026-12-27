"""V8-2R2，冻结原底盘，SAC 仅学习三个停车观测的首层权重和探索分布。"""

import math
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8r
from torch import nn
from v8_archive import read
from v76pure_sample import CHASSIS, metrics

B = sac.bounds(8050)
INPUTS = 3
TAG = 82.25
OBS = sac.OBS + INPUTS
PARENT = Path("reference/rl-v82screen/screen")


def parent(batch):
    if batch not in (8050, 6700):
        raise ValueError("unregistered SAC parent")
    import hashlib
    import io

    w = np.load(PARENT / "models.npz")["ema"][(batch - 5000) // 50]
    meta = next(r for r in read(PARENT / "summary.tsv.gz") if int(r["batch"]) == batch)
    buf = io.BytesIO()
    np.save(buf, w)
    assert hashlib.sha256(buf.getvalue()).hexdigest() == meta["sha256"]
    return w


class StopLayer(nn.Module):
    def __init__(self, base):
        super().__init__()
        self.base = base
        self.extra = nn.Linear(INPUTS, 256, bias=False)
        nn.init.zeros_(self.extra.weight)

    def forward(self, x):
        return self.base(x[..., : sac.OBS]) + self.extra(x[..., sac.OBS :])


class Policy(sac.Policy):
    def __init__(self):
        super().__init__()
        self.net.requires_grad_(False)
        self.net[0] = StopLayer(self.net[0])
        self.perm = torch.cat([self.perm, torch.arange(sac.OBS, OBS)])
        self.sign = torch.cat([self.sign, torch.ones(INPUTS)])

    @torch.no_grad()
    def start(self, w):
        assert w.shape == (CHASSIS,) and w.dtype == np.float32
        i = 0
        for layer in (self.net[0].base, self.net[2], self.net[4]):
            for p in layer.parameters():
                p.copy_(torch.from_numpy(w[i : i + p.numel()]).view_as(p))
                i += p.numel()
        assert i == len(w)
        self.net[0].extra.weight.zero_()

    @torch.no_grad()
    def native(self):
        layers = (self.net[0].base, self.net[2])
        common = [p for layer in layers for p in layer.parameters()]

        def export(head):
            params = [*common, *head.parameters(), self.net[0].extra.weight]
            vec = nn.utils.parameters_to_vector(params).cpu().numpy()
            return np.append(vec, np.float32(TAG))

        return export(self.net[4]), export(self.spread)

    def export(self):
        return self.native()[0]


class FineTune(v8r.SAC):
    policy_type = Policy
    obs = OBS

    def schedule(self, batch):
        # The clock here starts at unfreeze, not at the start of replay collection.
        f = min(1.0, batch / 100) * (
            0.35 + 0.65 * (1 + math.cos(math.pi * min(1.0, batch / 1500))) / 2
        )
        self.lr.copy_(torch.tensor([2e-5 * f, 1.2e-4, 5e-5]))
        self.b.copy_(torch.from_numpy(B))

    @torch.no_grad()
    def start(self, batch):
        self.actor.start(parent(batch))
        self.log_alpha.copy_(torch.tensor([0.001, 0.010]).log())
        self.schedule(0)


def reward_bonus(m, stop):
    # Only after the raw command and the causal reference have both settled.
    zero = (
        (m["raw_v"] == 0)
        & (m["raw_w"] == 0)
        & (m["mid_raw_v"] == 0)
        & (m["mid_raw_w"] == 0)
        & (m["ref_v"] == 0)
        & (m["ref_w"] == 0)
        & (m["mid_ref_v"] == 0)
        & (m["mid_ref_w"] == 0)
    )
    # Avoid encouraging a violent brake. Penalize slow creep even before latch.
    precision = 0.17 / (1 + (m["ev"] / 0.016) ** 2) + 0.12 / (1 + (stop[..., 0] / 0.35) ** 2)
    smooth = 0.10 / (1 + (m["slew"] / 0.09) ** 2)
    return zero * (precision + smooth) * (m["dt"] / 0.02)


def pack(rows, extra, batch):
    if extra.shape != (*rows.shape[:2], 10):
        raise ValueError("fixed ball with stop history required")
    data = v8r.pack(rows, extra[..., :4], batch)
    bonus = reward_bonus(metrics(rows), extra[..., 4:7]).ravel()
    data[:, sac.R] += bonus
    data[:, sac.TAG + 6 + sac.LABELS.index("park")] += bonus
    # 137 observation + 35 privileged. Drop fixed-ball x/y/vx (always constant
    # for the fixed fixture); the actor never reads even one privileged column.
    for start, j in ((0, 4), (sac.STATE, 7)):
        k = start + sac.OBS
        data[:, k + 3 : k + 13] = data[:, k : k + 10].copy()
        data[:, k : k + 3] = extra[..., j : j + 3].reshape(-1, 3)
    return data


def snapshot(path, net, replay, ema, rng, phase, batch, **extra):
    """A bank ends on a timeout. No live physics or estimator state crosses it."""
    if batch % 50:
        raise ValueError("checkpoint must end on a course boundary")
    tmp = path.with_suffix(".tmp")
    cuda = net.lr.is_cuda
    torch.save(
        dict(
            phase=phase,
            batch=batch,
            net=net.checkpoint(),
            ema=torch.from_numpy(ema),
            capacity=len(replay.data),
            cursor=replay.cursor,
            count=replay.count,
            pool=replay.data[: replay.count].cpu().clone(),
            rng=rng.bit_generator.state,
            cpu=torch.get_rng_state(),
            cuda=torch.cuda.get_rng_state() if cuda else None,
            **extra,
        ),
        tmp,
    )
    tmp.replace(path)


def restore(path, net, rng, replay_type=v8r.Replay):
    d = torch.load(path, map_location="cpu", weights_only=True)
    s = d.pop("net")
    for name in ("actor", "q", "target"):
        getattr(net, name).load_state_dict(s[name])
    with torch.no_grad():
        net.log_alpha.copy_(s["log_alpha"])
        net.b.copy_(s["bounds"])
        net.lr.copy_(s["lr"])
    net.updates = s["updates"]
    for i, (opt, st) in enumerate(zip(net.optim, s["optim"], strict=True)):
        opt.load_state_dict(st)
        opt.param_groups[0]["lr"] = net.lr[i]
    replay = replay_type(d.pop("capacity"), device=net.lr.device)
    replay.count, replay.cursor = d.pop("count"), d.pop("cursor")
    replay.data[: replay.count].copy_(d.pop("pool"))
    rng.bit_generator.state = d.pop("rng")
    torch.set_rng_state(d.pop("cpu"))
    cuda = d.pop("cuda")
    if cuda is not None:
        torch.cuda.set_rng_state(cuda)
    return replay, d.pop("ema").numpy().copy(), d
