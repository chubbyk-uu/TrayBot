"""从实测驻车轨迹回算策略对各输入的局部响应。不改策略，不让改过的输入进入仿真。"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from v76 import Actor
from v76pure_eval import save
from v76pure_reward import terms
from v76pure_sample import Sampler, inputs, metrics
from v76pure_report import read
from v76tray import frozen_chassis


@torch.no_grad()
def probe(drive, tray, half, batch, sigma, *, adaptive=False, other=None):
    spec = dict(fixed=False, seed=150000000, height=830, mode="fixed_mass", seconds=128,
                speed=0., tilt=0., kind="flat", challenge={}, half=half)
    sim = Sampler([spec])
    if adaptive:
        # Zero draws keep the closed loop deterministic. Capture the exact pre-action
        # scale that the training sampler would use at those same measurements.
        calls = [sim.adaptive_tray(drive, tray, np.zeros((1, 800, 4), "f"), sigma) for _ in range(8)]
        rows = np.concatenate([r[0] for r, _, _ in calls])
        sigma = np.concatenate([s[0, :, 2:] for _, _, s in calls])[-1200:]
    else:
        rows = np.concatenate([sim.collect(drive, tray, count=800)[0] for _ in range(8)])
    m = metrics(rows)
    assert (m["episode"] == 0).all() and m["end"][-1] == 1
    rows = rows[-1200:]
    m, x = metrics(rows), inputs(rows)
    actor = Actor(tray=True)
    torch.nn.utils.vector_to_parameters(torch.from_numpy(tray), actor.net.parameters())
    observations = torch.tensor(x["tray"])

    def output(obs):
        return np.rad2deg(.48*torch.tanh(actor(obs)*.5).numpy().astype(float))

    target = output(observations)
    np.testing.assert_allclose(target, np.rad2deg(x["target"][:, 2:]), atol=2e-5)
    result = dict(batch=batch, half=half, pitch=np.degrees(m["gp"].std()),
                  roll=np.degrees(m["gr"].std()), pitch_goal=target[:, 0].std(),
                  roll_goal=target[:, 1].std(), parked=m["parked"].mean(),
                  tray_score=terms(m, free=True)["tray"].mean(), joint_rate=m["joint_rate"].mean(),
                  slew=m["tray_slew"].mean())
    # Replay the same conditional means with and without independent training
    # draws. Do not feed the perturbed actions back into the vehicle.
    u = x["mean"][:, 2:].astype(float)
    z = np.random.default_rng(1652300000).standard_normal((64, len(u), 2))
    noisy = .48*np.tanh(.5*(u + z*sigma))
    for label, goals in (("closed", .48*np.tanh(.5*u)[None]), ("noise", noisy)):
        d = np.linalg.norm(np.diff(goals, axis=1), axis=2)
        result[label+"_slew"] = d.mean()
        result[label+"_over004"] = (d > .004).mean()
    result["noise_pitch_deg"], result["noise_roll_deg"] = np.rad2deg(
        (noisy-.48*np.tanh(.5*u)).std((0, 1)))
    result.update(sensitivity(observations, target, output))
    if other is not None:
        # Replay the second policy on this history without feeding its actions back.
        torch.nn.utils.vector_to_parameters(torch.from_numpy(other), actor.net.parameters())
        response = sensitivity(observations, output(observations), output)
        result.update({"other_"+k: v for k, v in response.items()})
    return result


def sensitivity(observations, target, output):
    result = {}
    # Each channel is clamped to its own measured mean for the same tail.
    for name, fields in (("ball", range(19, 23)), ("position", (19, 20)), ("velocity", (21, 22)),
                         ("joint", range(6, 10)), ("previous", (17, 18)), ("feed", (27, 28)),
                         ("tray_imu", (15, 16, 29, 30)), ("body", (*range(6), *range(10, 15)))):
        indexes = [31*k+i for k in range(6) for i in fields]
        z = observations.clone()
        z[:, indexes] = observations[:, indexes].mean(0)
        y = output(z)
        for i, axis in enumerate(("pitch", "roll")):
            result[axis+"_"+name+"_rms"] = np.sqrt(np.mean((target[:, i]-y[:, i])**2))
            result[axis+"_"+name+"_held"] = y[:, i].std()
    return result


def compare_noise(root):
    """On the archived policy, only change the scale of the same Gaussian draws."""
    row = read(root/"updates.tsv.gz")[-1]
    sigma = np.array([float(row[k]) for k in ("pitch_std", "roll_std")])
    data = []
    drive, tray = frozen_chassis(), np.load(root/"ema.npy")
    for half in (False, True):
        old = next(r for r in read(root/"sensitivity.tsv") if r["batch"] == "3200"
                   and r["half"] == str(half))
        for adaptive in (False, True):
            r = probe(drive, tray, half, 3200, sigma, adaptive=adaptive)
            for k in ("pitch", "roll", "closed_slew", "closed_over004", "noise_slew", "noise_over004"):
                if not (adaptive and k.startswith("noise")):
                    assert abs(float(old[k]) - r[k]) < 1e-6, k
            data.append(dict(adaptive=adaptive, **r))
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--batches", type=int, nargs="+", default=[1000, 2000, 2500, 3000, 3200])
    p.add_argument("--compare-noise", action="store_true", help="paired draws on the archived 2a EMA")
    a = p.parse_args()
    if a.compare_noise:
        save(a.out, compare_noise(a.root))
        raise SystemExit
    adaptive = "tray_park_scale" in json.loads((a.root/"config.json").read_text())
    w = frozen_chassis()
    updates = read(a.root/"updates.tsv")
    rows = [probe(w, np.load(a.root/f"batch-{n:04d}/ema.npy"), half, n,
                  np.array([float(updates[n-1][k]) for k in ("pitch_std", "roll_std")]),
                  adaptive=adaptive)
            for n in a.batches for half in ((False, True) if n == 3200 else (False,))]
    save(a.out, rows)
    print(len(rows), "parked replays")
