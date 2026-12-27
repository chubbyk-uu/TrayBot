"""离线分解同一观测下三个新增输入的影响，不将反事实动作送入仿真。"""

import argparse
from pathlib import Path

import numpy as np
import torch
from v8_archive import read, save
from v8_grade import grades
from v8_stop import B, Policy, parent, sac
from v76pure_sample import CHASSIS, Sampler, inputs, metrics
from v761b_eval import roads, simulate


@torch.no_grad()
def measure(folder):
    w = np.load(folder / "ema.npy")
    net = Policy()
    net.start(w[:CHASSIS])
    net.net[0].extra.weight.copy_(torch.from_numpy(w[CHASSIS:-1].reshape(256, 3)))
    np.testing.assert_array_equal(w, net.export())
    specs = [
        s
        for g in grades(False)
        for s in g
        if s["kind"] == "uphill" and s["grade"] == 12 and s["seconds"] == 40
    ]
    pool = Sampler(specs)
    noise = np.zeros((20, 500, 4), "f")
    data = [sac.sample(pool, net.native(), noise, B) for _ in range(4)]
    rows, extra = (np.concatenate(a, axis=1) for a in zip(*data, strict=True))
    ref = read(folder / "slope.tsv.gz")
    for s, d, e in zip(specs, rows, extra, strict=True):
        m = metrics(d)
        x = inputs(d)
        o = torch.tensor(np.column_stack((x["chassis"], e[:, 4:7])))
        mu = net(o)[:, 0]
        np.testing.assert_allclose(mu, x["mean"][:, 0], atol=2e-5)
        output = 12 * torch.tanh(mu / 2)

        def diff(columns, o=o, output=output):
            reduced = o.clone()
            reduced[:, columns] = 0
            return (output - 12 * torch.tanh(net(reduced)[:, 0] / 2)).numpy()

        change = diff(slice(-3, None))
        effects = [diff(i) for i in (-3, -2, -1)]
        r = next(
            r
            for r in ref
            if r["kind"] == "uphill" and all(str(s[k]) == r[k] for k in ("deck", "height", "mode"))
        )
        assert np.all(m["episode"] == 0) and str(int(m["parked"][-1])) == r["locked_final"]
        late = slice(800, None)
        a = x["wheel"][late, 0] * 12
        windows = np.lib.stride_tricks.sliding_window_view(a, 20)
        k = np.argmax(np.abs(windows[:, ::2].mean(1) - windows[:, 1::2].mean(1))) + 800

        def alt(y, k=k):
            return float((y[k : k + 20 : 2].mean() - y[k + 1 : k + 20 : 2].mean()) / 2)

        yield {
            "height": s["height"],
            "mode": s["mode"],
            "deck": s["deck"],
            "locked": r["locked_final"],
            "alarm": r["alarm25"],
            "drift_mm": r["distance_mm"],
            "speed": m["v"][late].mean(),
            "wheel": x["wheel"][late, 0].mean() * 12,
            "delta": change[late].mean(),
            "travel": effects[0][late].mean(),
            "slow": effects[1][late].mean(),
            "recent": effects[2][late].mean(),
            "peak_s": k * 0.02,
            "amplitude": alt(x["wheel"][:, 0] * 12),
            "delta25": alt(change),
            "travel25": alt(effects[0]),
            "slow25": alt(effects[1]),
            "recent25": alt(effects[2]),
        }


def road_origin(folder):
    # Diagnose the first candidate's changed fixed-ball scores, including before the first command.
    base = Path("reference/rl-v82screen/review/sac-8050")

    def scores(path):
        return {
            (row["half"], row["id"]): row
            for row in read(path / "roads.tsv.gz")
            if row["profile"] == "level"
        }

    before, after = scores(base), scores(folder / "dev")
    specs = dict(roads())
    for key, u in before.items():
        v = after[key]
        if u["passed"] == v["passed"]:
            continue
        half, name = key
        k = 1 + int(half == "True")
        job = dict(specs[name], pure=True, half=k == 2, profile="level", audit=True)
        a, b = [simulate(w, job) for w in (parent(8050), np.load(folder / "ema.npy"))]
        for (m, _), row in ((a, u), (b, v)):
            assert m["speed_mae"] == float(row["speed"])
        d = np.abs(b[1] - a[1])
        yield {
            "half": half,
            "id": name,
            "old_mae": u["speed"],
            "new_mae": v["speed"],
            "first_ref_ms": np.flatnonzero(b[1][:, 8])[0] / k,
            "first_wheel_diff_ms": np.flatnonzero(d[:, 14] > 1e-6)[0] / k,
            "x_gap_2s_mm": 1000 * d[2000 * k - 1, 10],
            "x_gap_4500ms_mm": 1000 * d[4500 * k - 1, 10],
            "v_gap_5s_mps": d[5000 * k - 1, 6],
        }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    root = p.parse_args().root
    torch.set_num_threads(1)
    for f in sorted(root.glob("*/tune/[0-9]*/slope.tsv.gz")):
        save(f.parent / "effect.tsv", list(measure(f.parent)))
    save(root / "road-origin.tsv", list(road_origin(root / "primary/tune/00050")))
