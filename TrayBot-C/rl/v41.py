"""V4.1 联合 DAgger。按梯度样本数固定各组占比，采样和部署均使用原生 200 Hz 学生。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn.functional import smooth_l1_loss

from bc_data import check_split, masks
from e6 import write, check
from manual import run, fingerprint
from manual_check import sticks
from manual_train import draw
from shadow import collect
from torque_noise import TorqueNoise
from v4 import actor, baseline

CAPS = np.array([8, 8, 4, 4], np.float32)
SPLIT = {"drive": 300, "obstacle": 300, "sport": 150, "domain": 150, "stop": 100}
SEEDS = (84100001, 84100002, 84100003)


def roads(first):
    cases = []
    for i in range(48):
        seed = first + i
        rng = np.random.default_rng(seed)

        def draw_value(a, b, rng=rng):
            return round(rng.uniform(a, b), 5)

        if i < 32:
            kind = ("step", "pit", "groove", "route", "rough", "step", "groove", "wave")[i % 8]
        else:
            kind = ("uphill", "downhill", "flat", "flat")[i % 4]
        speed = draw_value(0.8, 2.1)
        s = dict(kind=kind, seed=seed, speed=speed)
        if kind != "flat":
            s["start"] = round(speed * draw_value(1.65, 2.25), 4)
        if kind in ("step", "groove", "pit"):
            s.update(
                length=draw_value(0.18, 0.38),
                side=str(rng.choice(["both", "left", "right"], p=[0.2, 0.4, 0.4])),
                sharp=kind != "pit" and rng.random() < 0.7,
                mm=draw_value(9, 25 if kind == "step" else 40),
            )
        if kind in ("uphill", "downhill", "route"):
            s.update(grade=draw_value(4, 16))
        if kind in ("rough", "route"):
            s.update(mm=draw_value(5, 18), length=draw_value(4, 5.3))
        if kind == "wave":
            s.update(mm=draw_value(10, 35), length=draw_value(1.2, 2))
        if kind == "flat":
            s.update(maneuver=("brake", "slalom", "turn", "straight")[(i - 32) // 4])
            if s["maneuver"] in ("slalom", "turn"):
                s["yaw"] = float(rng.choice([-1, 1])) * draw_value(0.2, 0.58)
        if i >= 32 or rng.random() < 0.2:
            s["challenge"] = dict(wheel_mu=draw_value(0.24, 1.05), payload_kg=draw_value(0, 2.8))
        if rng.random() < 0.25:
            s.update(
                height=int(rng.integers(67, 104)) * 10,
                mode=str(rng.choice(["fixed_mass", "linear_density"])),
            )
        if rng.random() < 0.3:
            s.update(
                lag_ms=draw_value(0.5, 3),
                latency_ms=draw_value(5, 13),
                jitter_us=int(rng.integers(200, 2500)),
                drop=draw_value(0.01, 0.07),
            )
        cases.append(dict(id=f"joint/{seed}", spec=s, group="obstacle" if i < 32 else "domain"))
    check_split(cases)
    return cases


def steering(seed, group):
    c = dict(seed=seed, id=str(seed), arena=False, sport=group == "sport", seconds=20)
    if group == "stop":
        cmd = np.zeros((2000, 2))
        if seed % 4:
            cmd[150:860] = np.random.default_rng(seed).uniform([-0.95, -0.55], [0.95, 0.55])
    elif seed % 3 == 1:
        cmd = sticks(c)
    else:
        cmd = draw(seed, c["sport"], 20)
    return c, cmd


def sample_round(w, first, out, match):
    buckets = {k: [] for k in SPLIT}
    rows = []

    def add(group, seed, m, x, y, valid, details):
        check(np.isfinite(x).all() and np.isfinite(y).all() and np.all(abs(y) <= CAPS), seed)
        if m["end"] != "time":
            valid[-60:] = False
        a = np.column_stack((x[valid], y[valid] / CAPS)).astype("f")
        check(a.shape[1] == 289, seed)
        buckets[group].append(a)
        rows.append(
            dict(
                group=group,
                seed=seed,
                seconds=m["duration_s"],
                end=m["end"],
                kept=len(a),
                source=details,
            )
        )

    cases = roads(first)
    for start in (0, 24):
        group = cases[start : start + 24]
        b = collect(group, w, 20, record=False)
        for j, (c, r) in enumerate(zip(group, b.rows, strict=True)):
            labels = b.label(j)
            x = b.states[j, : r["decisions"], :285]
            np.testing.assert_array_equal(x[:, 246:250], (labels["previous"] / CAPS).astype("f"))
            clean, recovery, _ = masks(labels)
            add(
                c["group"],
                c["spec"]["seed"],
                r,
                x,
                labels["limited"],
                clean | recovery,
                json.dumps(c["spec"], sort_keys=True),
            )

    def manual(i):
        group = "drive" if i < 32 else "sport" if i < 48 else "stop"
        seed = first + 100 + i
        c, cmd = steering(seed, group)
        teacher = i % 4 == 0 and group != "stop"
        m, _, s = run(
            c,
            ("student", w),
            cmd=cmd,
            enhanced=True,
            collect=True,
            match_profile=match and c["sport"],
            mask=15 if teacher else 0,
        )
        return (
            group,
            seed,
            m,
            s[:, :285],
            s[:, 285:289],
            s[:, 289] > 0,
            ("expert/" if teacher else "student/") + fingerprint(cmd),
        )

    with ThreadPoolExecutor(18) as pool:
        for args in pool.map(manual, range(56)):
            add(*args)
    write(out, rows)
    return {k: np.concatenate(v) for k, v in buckets.items()}


@torch.no_grad()
def retain(data, key, teacher, fraction):
    """保留原学生的部分纵向道路动作和运动档差动，不改变执行接口。"""
    if fraction and key in ("obstacle", "domain", "sport"):
        for a in data.split(8192):
            wheels = a[:, 285:287]
            delta = teacher(a[:, :285])[:, :2] - wheels
            if key == "sport":
                correction = (delta[:, 1] - delta[:, 0]) * 0.5 * fraction
                wheels[:, 0] -= correction
                wheels[:, 1] += correction
            else:
                wheels.add_(delta.mean(1, keepdim=True), alpha=fraction)
            wheels.clamp_(-1, 1)
    return data


def train(out, seed, rounds, steps, lr, steer, anchor, match):
    out.mkdir()
    start = time.monotonic()
    torch.use_deterministic_algorithms(True)
    torch.manual_seed(seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    w = baseline()
    net = actor(w, device)
    teacher = actor(w, device) if anchor else None
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    noise = TorqueNoise("noise", seed, device)
    memory = {k: [] for k in SPLIT}
    stats = []
    for r in range(rounds):
        first = 85000000 + SEEDS.index(seed) * 100000 + r * 1000
        batch = sample_round(w, first, out / f"samples-{r}.tsv", match)
        for k, v in batch.items():
            memory[k].append(retain(torch.from_numpy(v).to(device), k, teacher, anchor))
        data = {k: torch.cat(v) for k, v in memory.items()}
        for i in range(steps):
            a = torch.cat(
                [v[torch.randint(len(v), (SPLIT[k],), device=device)] for k, v in data.items()]
            )
            x = noise.shift(a[:, :285], noise.draw(len(a))[0])
            mu = net.mean(x)
            error = mu.tanh() - a[:, 285:]
            loss = (
                smooth_l1_loss(error, torch.zeros_like(error), beta=0.05) + 1.0e-4 * mu.square().mean()
            )
            if steer:
                diff = (error[300:600, 1] - error[300:600, 0]) * 0.5
                loss += steer * smooth_l1_loss(diff, torch.zeros_like(diff), beta=0.02)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            if i % 40 == 39 or i == steps - 1:
                stats.append(
                    dict(
                        seed=seed,
                        round=r,
                        step=i + 1,
                        lr=lr,
                        steer=steer,
                        anchor=anchor,
                        match=match,
                        device=device,
                        loss=loss.item(),
                        elapsed=time.monotonic() - start,
                    )
                )
        w = net.export()
        np.savez(out / f"joint-{r}.npz", weights=w, hz=200, ema=True)
    write(out / "loss.tsv", stats)
    print(seed, stats[-1])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("seed", type=int, choices=SEEDS)
    p.add_argument("--rounds", type=int, default=5)
    p.add_argument("--steps", type=int, default=360)
    p.add_argument("--lr", type=float, default=1e-4)
    p.add_argument("--steer", type=float, default=0.15)
    p.add_argument("--anchor", type=float, default=0.0)
    p.add_argument("--match", action="store_true")
    train(**vars(p.parse_args()))
