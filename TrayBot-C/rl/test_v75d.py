"""两条推理路径都要保持旧模型闭环，附加通道只依赖当前和历史测量。"""

import numpy as np
import torch
from v7 import init
from v72 import D
from v74 import WORLD, Grid, engine
from v74_eval import replay
from v75c import Course, course
from v75d import BASE, MEMORY, model


def check():
    seed = 610000000
    init(seed)
    rng = np.random.default_rng(seed)
    m = model("cpu")
    old = np.load(BASE)
    weights = m.actor.export()
    _, specs = course(seed, 200)
    new = [dict(s, features=MEMORY) for s in specs]
    z = np.zeros((24, 800, 4), "f")
    a = Course(specs).sample(old, z, Grid())
    b = Course(new).sample(weights, z, Grid())
    for lo, hi in ((0, 164), (164, 364), (364, 436)):
        offset = 0 if lo == 0 else 8 if lo == 164 else 16
        np.testing.assert_array_equal(a[..., lo:hi], b[..., lo + offset : hi + offset])
    assert b.shape == (24, 800, 452)
    # The very first stick sample can already command motion. Check its own
    # contribution instead of assuming a zero command for every reset.
    first = b[b[..., -2] == 1].astype(float)
    gain = 1 - np.exp(-((3 * first[:, 27] / 0.2) ** 2) - (first[:, 28] / 0.2) ** 2)
    ev = first[:, 160] * 0.4
    np.testing.assert_allclose(
        first[:, D], gain * 0.2 * np.clip(ev, -0.4, 0.4), atol=1e-10
    )
    np.testing.assert_allclose(
        first[:, D + 1], gain * 0.8 * np.clip(ev, -1, 1), atol=1e-10
    )
    assert not first[:, D + 2 : D + 6].any()
    assert (b[..., D : D + 8].std((0, 1)) > 0).all()
    for half in (False, True):
        plan = [dict(s, half=half) for s in specs[:3]]
        _, x = engine(WORLD)(plan, old)
        _, y = engine(MEMORY)(plan, weights)
        np.testing.assert_array_equal(x, y)
        c = {"seed": seed, "arena": False, "sport": True}
        cmd = np.zeros((700, 2))
        cmd[100:400] = [1.2, 0.6]
        np.testing.assert_array_equal(
            replay(c, old, WORLD, half, cmd)[1],
            replay(c, weights, MEMORY, half, cmd)[1],
        )
    with torch.no_grad():
        m.actor.projection.normal_(0, 0.003)
        sim = Course(new)
        noise = rng.standard_normal((24, 256, 4), dtype="f") * 0.02
        c = sim.sample(m.actor.export(), noise, Grid())
        x = torch.from_numpy(c[:, :, :172].copy()).flatten(0, 1)
        y = m.actor(x)
        np.testing.assert_allclose(
            y.numpy(), c[..., 416:420].reshape(-1, 4), atol=2.0e-5
        )
        mirror = torch.cat(
            (x[:, m.actor.perm] * m.actor.sign, x[:, D:] * m.actor.parity), 1
        )
        torch.testing.assert_close(m.actor(mirror), y * m.actor.flip)
        c[..., 172:208] = rng.normal(size=c[..., 172:208].shape)
        assert torch.equal(y, m.actor(torch.from_numpy(c[..., :172]).flatten(0, 1)))
        assert not c[(c[..., 27] == 0) & (c[..., 28] == 0)][:, D : D + 8].any()
        assert np.max(np.abs(c[..., D])) <= 2
        assert np.max(np.abs(c[..., D + 3])) <= 2
    print("旧模型逐拍等价，双步长驾驶、复位、因果输入和镜像检查通过")


if __name__ == "__main__":
    check()
