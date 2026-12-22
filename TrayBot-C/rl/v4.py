"""200 Hz 原生学生。前 285 维是唯一策略输入，其余列只能用于训练或诊断。"""
from dataclasses import dataclass
import hashlib
import json

import numpy as np
import torch

from bc_eval import weights
from student import INPUTS, HIDDEN, SIZE, ROOT, Student, native

FROZEN = ROOT/"reference/rl-e25g"
PRIMARY = 1249002
OBS, PRIV, STEPS = INPUTS+1, 40, 3200


def check(w):
    if (w.shape != (SIZE+HIDDEN+1,) or w.dtype != np.float32 or w[-1]!=2
            or not np.isfinite(w).all() or OBS != 285):
        raise ValueError("必须使用带积分保护的 285 维学生")
    return w


def load(path):
    p = weights(path)
    if p["hz"]!=200 or not p["ema"]:
        raise ValueError("需要启用 EMA 的 200 Hz 权重")
    return check(p["weights"])


def baseline(seed=PRIMARY):
    path = FROZEN/f"bounded-{seed}.npz"
    sums = dict(line.split()[::-1] for line in (FROZEN/"weights.sha256").read_text().splitlines())
    if hashlib.sha256(path.read_bytes()).hexdigest()!=sums[path.name]:
        raise ValueError("冻结基线已改变")
    return load(path)


def actor(w, device):
    net = Student(bounded=True)
    flat = torch.from_numpy(check(w).copy())
    layer = flat[:INPUTS*HIDDEN].view(HIDDEN,INPUTS)
    extra = flat[SIZE:-1]
    flat = torch.cat((torch.column_stack((layer,extra)).flatten(),flat[INPUTS*HIDDEN:SIZE]))
    torch.nn.utils.vector_to_parameters(flat,net.net.parameters())
    np.testing.assert_array_equal(net.export(),w)
    return net.to(device)


@dataclass
class Batch:
    rows: list
    data: np.ndarray
    trace: np.ndarray

    @property
    def states(self):
        return self.data[:,:,:OBS+PRIV]

    @property
    def mu(self):
        return self.data[:,:-1,OBS+PRIV:OBS+PRIV+4]

    @property
    def raw(self):
        return self.data[:,:-1,OBS+PRIV+4:OBS+PRIV+8]

    @property
    def cost(self):
        return self.data[:,:-1,-13:]

    @property
    def lengths(self):
        return np.array([r["decisions"] for r in self.rows])


def roll(cases, w, rng, sigma, *, ends=None, jobs=24, record=False, stand=False):
    n = len(cases)
    if ends is None:
        ends = [STEPS]*n
    eps = rng.standard_normal((n,STEPS,4),dtype="f")*np.asarray(sigma,"f")
    specs = json.dumps([c["spec"] for c in cases],allow_nan=False)
    raw,x,t = native.student_online(str(ROOT),specs,check(w),eps,ends,jobs,record,stand)
    rows = json.loads(raw)
    for r,stop in zip(rows,ends,strict=True):
        if not r["valid"] or r["end"]=="numeric" or r["decisions"]>stop or not r["decisions"]:
            raise RuntimeError("无效仿真")
        if r["cut"] and (r["decisions"]!=stop or stop>=STEPS or r["end"]!="running"):
            raise RuntimeError("截断时钟不符")
    if x.shape != (n,STEPS+1,OBS+PRIV+8+13) or not np.isfinite(x).all():
        raise RuntimeError("采集列异常")
    return Batch(rows,x,t)
