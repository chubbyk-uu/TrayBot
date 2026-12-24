"""Check the exact centered mean in native training and evaluation."""

import numpy as np
import torch
from v76s_road import BASE, Road, action, columns
from v761_eval import actor, simulate
from v761_train import D, M, S
from v761b_course import pool


def check():
    w = np.load(BASE.parent / "actor.npy")
    plan = Road.draw(1, Road.seed)
    plan[0] = {
        "kind": "flat",
        "speed": 1.2,
        "seed": plan[0]["seed"],
        "vary": False,
        "swing": False,
    }
    b = pool(plan).rollout(6500, w, np.zeros((48, 420, 2), "f"))
    t = torch.from_numpy(b.reshape(-1, b.shape[-1]))
    assert (t[:, 127] > 0).any() and (t[:, 127] == 0).any()
    model = actor(w[:-1]).float()
    y = action(model, t)
    torch.testing.assert_close(y, t[:, 2 * S : 2 * S + 2], atol=2e-5, rtol=1e-5)
    _, x = simulate(w, dict(plan[0], audit=True))
    np.testing.assert_array_equal(
        x[19:8400:20, 6:8].astype("f"), b[0, :, M + 12 : M + 14]
    )
    z = t.clone()
    z[:, D:] = torch.randn_like(z[:, D:])
    torch.testing.assert_close(y, action(model, z), atol=0, rtol=0)
    assert not columns()[123:128].any()
    print("V76S sampler/actor, privilege and locked columns OK")


if __name__ == "__main__":
    check()
