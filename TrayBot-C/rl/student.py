"""V4 独立四路力矩策略。推理时只需要学生观测和权重。"""
import json

import numpy as np
import torch
from torch import nn

from batch import ROOT, native

INPUTS, CHANNELS, FRAMES, STRIDE_MS, HIDDEN, SIZE = native.student_sizes
HISTORY = FRAMES * CHANNELS
CAPS = np.array([8, 8, 4, 4], dtype=np.float32)


class Student(nn.Module):
    def __init__(self, heading=False, *, accumulate=False, bounded=False):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(INPUTS, HIDDEN), nn.Tanh(),
                                 nn.Linear(HIDDEN, HIDDEN), nn.Tanh(), nn.Linear(HIDDEN, 4))
        positions = torch.tensor(native.student_reflection, dtype=torch.long)
        self.bounded = bounded
        self.accumulate = accumulate or bounded
        self.heading = heading or self.accumulate
        if self.heading:
            # Preserve the initial policy and RNG stream for paired experiments.
            first = self.net[0]
            first.weight = nn.Parameter(torch.cat((first.weight.detach(), torch.zeros(HIDDEN, 1)), dim=1))
            first.in_features += 1
            positions = torch.cat((positions, torch.tensor([-INPUTS-1])))
        self.register_buffer("order", positions.abs()-1, persistent=False)
        self.register_buffer("sign", positions.sign().float(), persistent=False)
        self.register_buffer("swap", torch.tensor([1, 0, 2, 3]), persistent=False)
        self.register_buffer("direction", torch.tensor([1., 1., 1., -1.]), persistent=False)

    def reflect(self, x):
        return x.index_select(-1, self.order) * self.sign

    def mean(self, x):
        a = self.net(x)
        b = self.net(self.reflect(x))
        return .5 * (a + b.index_select(-1, self.swap) * self.direction)

    def forward(self, x):
        return self.mean(x).tanh()

    @torch.no_grad()
    def export(self):
        params = list(self.net.parameters())
        if self.heading:
            first = params[0]
            params[0] = first[:, :INPUTS].contiguous()
            params.append(first[:, INPUTS].contiguous())
        w = torch.nn.utils.parameters_to_vector(params).detach().cpu().float().numpy()
        if w.shape != (SIZE + int(self.heading)*HIDDEN,) or not np.isfinite(w).all():
            raise ValueError("无效学生权重")
        if self.accumulate:
            return np.append(w, np.float32(2 if self.bounded else 1))
        return w


def sample(specs, weights, hz, jobs=1, ema=True, trace=False, reuse_forward=True, stand=False):
    raw, data, log = native.student_sample(str(ROOT), json.dumps(specs, allow_nan=False),
                                           weights, jobs, hz, ema, trace, reuse_forward, stand)
    rows = json.loads(raw)
    for row in rows:
        if not row["valid"] or row["end"] == "numeric":
            raise RuntimeError("学生仿真无效")
    # For each case only data[:decisions] is valid. Never train on padding.
    return rows, data, log[:rows[0]["ticks"]]
