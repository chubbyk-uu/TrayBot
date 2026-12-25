"""在两种立柱质量完全相同的高度，检查质量模式标记对静止输出的影响。"""
import argparse
import sys
from pathlib import Path
import numpy as np
import torch
from v761_eval import MODES, actor, simulate
from v76pure_eval import save
from v76pure_sample import CHASSIS

sys.path.append(str(Path(__file__).resolve().parents[1]))
import geometry


def equivalent():
    c = geometry.hardware(geometry.read("traybot.json"), "d250")
    _, _, length, _ = geometry.assemble(c, 830, MODES[0])
    h = 830 + c["column_reference"]["length_mm"] - length
    a, b = [geometry.assemble(c, h, m)[0] for m in MODES]
    assert a.keys() == b.keys()
    for k in a:
        assert a[k][0] == b[k][0]
        for i in (1, 2, 3):
            np.testing.assert_array_equal(a[k][i], b[k][i])
    return int(h), a["mast"][1]


def probe(w, half=False):
    assert w.shape == (CHASSIS,)
    h, mass = equivalent()
    obs = torch.zeros(2, 134, dtype=torch.float64)
    obs[:, 125], obs[:, 127] = (h-830)/200, 1.
    obs[1, 126] = 1.
    with torch.no_grad():
        common = 12*torch.tanh(actor(w)(obs)[:, 0]/2).numpy()
    for i, mode in enumerate(MODES):
        spec = dict(mode=mode, height=h, test="stand", kind="flat", speed=1.2,
                    seed=1685640000, pure=True, ms=128000, profile="level", half=half)
        m, x = simulate(w, spec)
        yield dict(height=h, mass=mass, half=half, mode=mode, end=m["end"],
                   common=common[i], x_mm=x[-1, 10]*1000, net_mm=np.linalg.norm(x[-1, 10:12])*1000,
                   final_v=np.mean(abs(x[-1000:, 6])), locked=x[-1000:, 25].mean())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("actor", type=Path, nargs="+")
    args = p.parse_args()
    torch.set_num_threads(1)
    rows = [dict(source=w.parent.name, **r) for w in args.actor
            for half in (False, True) for r in probe(np.load(w), half)]
    save(args.out, rows)
