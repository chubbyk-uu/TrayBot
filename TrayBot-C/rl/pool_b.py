"""E4-B 每批 20 局，4 局常规动作、16 局地形与扰动。验证和预热用完整轨迹。"""

import argparse
import json
from pathlib import Path
import numpy as np

from bc_data import case, check_split, SEEDS
from e0 import new_run_target
from returns_v4 import discount, rewards as old_rewards, GAMMA as OLD_GAMMA
from reward_b import rewards, GAMMA
from v4 import baseline, roll, STEPS

SIGMA = (0.04, 0.04, 0.015, 0.015)
SEED = 1501000


def course(split, count):
    if split not in ("bvalue", "bcheck", "btrain", "bextra") or not 1 <= count <= 600:
        raise ValueError("工况池配置错误")
    rng = np.random.default_rng(SEEDS[split])
    batches = []
    for j in range(count):
        start = j * 48
        flat = [0, 1, 2, 3 if j % 2 else 4]
        kinds = [8, 9, 10, 11, 12, 13, 16, 17, 19, 20, 21, 24 + 17, 24 + 11, 24 + 12, 24 + 8, 24 + 9]
        if j % 3 == 1:
            kinds[11] = 14
        elif j % 3 == 2:
            kinds[11] = 15
        roads = [case(split, start + i) for i in kinds]
        # Two high impact cases, independently randomized. Never used to change acceptance.
        for c in roads[-2:]:
            s = c["spec"]
            speed = round(rng.uniform(1.75, 2.45), 5)
            s.update(
                side=rng.choice(["left", "right"]).item(),
                sharp=True,
                mm=round(rng.uniform(28, 44) if s["kind"] == "step" else rng.uniform(37, 50), 5),
                speed=speed,
                start=round(speed * rng.uniform(1.65, 2.3), 4),
            )
        rng.shuffle(roads)
        cases = [case(split, start + i) for i in flat] + roads
        ends = [STEPS] * 12 + rng.integers(1400, 1601, 8).tolist() if split == "btrain" else [STEPS] * 20
        batches.append((cases, ends))
    check_split([c for batch, _ in batches for c in batch])
    return batches


def run(out):
    out.mkdir(parents=True)
    w = baseline()
    with (out / "episodes.jsonl").open("x") as log:
        for split, count in (("bcheck", 16), ("bvalue", 60)):
            for j, (cases, ends) in enumerate(course(split, count)):
                seed = SEEDS[split] + j
                b = roll(cases, w, np.random.default_rng(seed), SIGMA, ends=ends, record=True)
                new, old = rewards(b), old_rewards(b)
                items = []
                for i, (c, r) in enumerate(zip(cases, b.rows, strict=True)):
                    n = r["decisions"]
                    early = r["end"] != "time"
                    if early:
                        ms = round(r["duration_s"] * 1000)
                        np.savez_compressed(
                            out / f"{split}-{c['spec']['seed']}.npz",
                            trace=b.trace[i, max(0, ms - 1500) : ms],
                            data=b.data[i, max(0, n - 300) : n],
                        )
                    g = discount(new[i, :n], GAMMA)
                    y = discount(old[i, :n], OLD_GAMMA)
                    print(
                        json.dumps(
                            dict(
                                **c,
                                split=split,
                                batch=j,
                                noise_seed=seed,
                                end=r["end"],
                                n=n,
                                ret=float(g[0]),
                                old=float(y[0]),
                                passed=r["pass"],
                            )
                        ),
                        file=log,
                    )
                    stride = 1 if split == "bcheck" else 5
                    pick = np.arange((j + i) % stride, n, stride)
                    items.append(
                        (b.states[i, pick], g[pick], y[pick], np.full(len(pick), j * 20 + i), n - pick)
                    )
                np.savez(
                    out / f"{split}-{j:02}.npz",
                    **dict(
                        zip(
                            ("x", "g", "y", "group", "remaining"),
                            [np.concatenate(a) for a in zip(*items, strict=True)],
                            strict=True,
                        )
                    ),
                )
                del b
    print("1520 full simulation requests")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.out)
