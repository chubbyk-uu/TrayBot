"""离线检查锁存列的改变量、闭环附近输入灵敏度和高杆失稳轨迹。模型只读。"""

import sys
from pathlib import Path

import numpy as np
import torch
from e6 import check, write
from v761_eval import PARK, actor, make_plan, simulate
from v761c import BASE


def slopes(model, h, density):
    x = torch.zeros(134, dtype=torch.double)
    x[125], x[126], x[PARK] = (h - 830) / 200, density, 1
    x.requires_grad_()
    # Actor.forward detaches its inputs in PPO. Recompute the same mirrored mean.
    y = (model.net(x)[0] + model.net(x[model.perm] * model.sign)[0]) / 2
    torch.testing.assert_close(y, model(x)[0])
    g = torch.autograd.grad(y, x)[0]
    return {
        "mu": y.item(),
        "drift": g[123].item(),
        "pitch": g[0:114:19].sum().item(),
        "rate": g[1:114:19].sum().item(),
        "prior_action": g[17:114:19].sum().item(),
        "gimbal": g[6:114:19].sum().item(),
        "speed_error": g[118].item(),
    }


def run(gate, out):
    out.mkdir()
    rows = []
    spans = []
    for arm, source in [("1b", BASE.parent), ("1c", gate)]:
        w = np.load(source / "actor.npy")
        e = np.load(source / "ema.npy")
        indices = np.flatnonzero(w != e)
        check(
            np.all((indices < 134 * 256) & (indices % 134 == PARK)), "non-park changes"
        )
        for label, weights in [("ema", e), ("park", w)]:
            model = actor(weights)
            for h in range(630, 1031, 50):
                for density in [0, 1]:
                    rows.append(
                        {
                            "arm": arm,
                            "model": label,
                            "height": h,
                            "density": density,
                            "change_norm": float(np.linalg.norm(w - e)),
                            **slopes(model, h, density),
                        }
                    )
            if arm == "1c":
                _, s, _ = next(c for c in make_plan() if c[0] == "park/1030-fixed_mass")
                m, x = simulate(weights, s)
                if label == "park":
                    prev = np.load(gate / "park-0-level-park_1030-fixed_mass.npz")
                    np.testing.assert_array_equal(prev["trace"], x[::10].astype("f"))
                for i in range(0, len(x), 2000):
                    window = x[i : i + 2000]
                    spans.append(
                        {
                            "model": label,
                            "from_s": i / 1000,
                            "end_s": (i + len(window)) / 1000,
                            "latched": window[:, 25].mean(),
                            "peak_mm": 1000 * abs(window[:, 10]).max(),
                            "peak_pitch_deg": np.rad2deg(abs(window[:, 13]).max()),
                            "wheel_nm": abs(window[:, 14:16]).max(),
                            "end": m["end"],
                        }
                    )
    write(out / "slopes.tsv", rows)
    write(out / "growth.tsv", spans)


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
