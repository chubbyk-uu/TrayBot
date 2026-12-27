"""仅诊断。前九拍给水平目标，检验第十拍切到驻车分支之后能否稳住。"""

import argparse
from pathlib import Path

import numpy as np
from v8_archive import save
from v8_baseline import tray_weights
from v8_stop import parent
from v76pure_reward import score, terms
from v76pure_sample import Sampler, inputs, metrics
from v76tray_eval import cases


def experiment(drive, tray, level, half=False):
    specs = [
        {
            "fixed": False,
            "deck": "learned",
            "seconds": 10.0,
            "height": s["height"],
            "mode": s["mode"],
            "speed": 0.0,
            "kind": "flat",
            "tilt": 0.0,
            "seed": s["seed"],
            "challenge": {},
            "half": half,
        }
        for name, s, _ in cases()
        if name.startswith("park/")
    ]
    pool = Sampler(specs)
    before = pool.collect(drive, np.zeros_like(tray) if level else tray, count=9)
    after = pool.collect(drive, tray, count=491)
    data = np.concatenate((before, after), 1)
    x = inputs(data)
    m = metrics(data)
    rewards = score(data, True)
    parts = terms(m, True)
    summary = []
    for i, s in enumerate(specs):
        end = np.flatnonzero(m["end"][i])[0]
        valid = slice(0, end + 1)
        g = x["target"][i, valid, 2]

        def frequency(a):
            if len(a) < 200 or a.std() < 1e-6:
                return None
            z = a[100:]
            return float(np.abs(np.fft.rfft(z - z.mean())).argmax() * 50 / len(z))

        summary.append(
            dict(
                half=half,
                height=s["height"],
                mode=s["mode"],
                level_first9=level,
                start=bool(m["parked"][i, 9]),
                end=int(m["end"][i, end]),
                samples=end + 1,
                unlock_peak=float(abs(g[:9]).max()),
                target_peak=float(abs(g).max()),
                target_hz=frequency(g),
                pitch_std=float(np.rad2deg(m["gp"][i, valid].std())),
                speed_mae=float(m["ev"][i, valid].mean()),
                sat=float(m["sat"][i, valid].mean()),
                tray_at_limit=float((m["deck_peak"][i, valid] >= 3.9999).mean()),
                net_mm=1000 * float(np.hypot(m["x"][i, end], m["y"][i, end])),
                ball_mm=1000 * float(np.sqrt((m["ball_rms"][i, valid] ** 2).mean())),
                reward=float(rewards[i, valid].sum()),
                **{"r_" + k: float(v[i, valid].mean()) for k, v in parts.items()},
            )
        )
    return summary


def run(weights, path):
    drive = parent(8050)
    rows = []
    for name, tray in [("old", tray_weights()[2]), ("sac", np.load(weights))]:
        for level in [False, True]:
            group = experiment(drive, tray, level)
            rows.extend(dict(model=name, **r) for r in group)
            print(
                name,
                level,
                sum(r["start"] for r in group),
                sum(r["end"] == 1 for r in group),
                round(np.mean([r["reward"] for r in group]), 1),
                next(r for r in group if r["height"] == 830 and r["mode"] == "fixed_mass"),
            )
    save(path, rows)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("weights", type=Path)
    p.add_argument("out", type=Path)
    opts = p.parse_args()
    run(opts.weights, opts.out)
