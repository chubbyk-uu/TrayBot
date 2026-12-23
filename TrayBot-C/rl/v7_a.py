"""单种子站立、稳球和冲量恢复。末批判定，开发复测始终严格碰框。"""

import sys
from pathlib import Path
import time
import json
import numpy as np
from e6 import write
from v7 import PPO, pool, init, N, T, S, SEED

BATCHES = 3000


def plan():
    rng = np.random.default_rng(150000000)
    cases = []
    for i in range(N):
        s = 1 if i % 2 else -1
        tilt = s * rng.uniform(0.4, 2)
        dx, dy = rng.uniform(-0.012, 0.012, 2)
        fx = fy = 0.0
        if i >= 8:
            if i < 16:
                fx = s * [3, 5, 7, 9][(i - 8) // 2]
            else:
                fy = s * [2, 3, 4, 5][(i - 16) // 2]
        cases.append([i, tilt, dx, dy, fx, fy, round(rng.uniform(1.5, 4.5), 3)])
    return np.array(cases, "f")


def metrics(b):
    m = b[:, 2 * S + 8 :]
    m = m[m[:, 0] > 0].astype(float)
    dt = m[:, 0]

    def avg(x):
        return float(np.average(x, weights=dt))

    def rms(i):
        return np.sqrt(avg(m[:, i]))

    return dict(
        end=int(m[-1, 1]),
        duration=round(dt.sum(), 4),
        ball_mm=1000 * rms(2),
        peak_mm=1000 * m[:, 3].max(),
        tilt_deg=np.rad2deg(rms(4)),
        speed=avg(m[:, 5]),
        yaw=avg(m[:, 6]),
        net_mm=1000 * np.linalg.norm(m[-1, 14:16]),
        max_mm=1000 * np.linalg.norm(m[:, 14:16], axis=1).max(),
        sat=avg(m[:, 11]),
        tray_deg=np.rad2deg(rms(13)),
        pitch_deg=np.rad2deg(m[-min(1200, len(m)) :, 17].std()),
        roll_deg=np.rad2deg(m[-min(1200, len(m)) :, 18].std()),
    )


def evaluate(p, w, index, half=False, out=None):
    b = p.rollout(w, False, np.zeros((N, 500, 4), "f"), plan(), 500, 1, False)
    rows = [dict(batch=index, half=half, case=i, **metrics(q)) for i, q in enumerate(b)]
    if out:
        np.savez_compressed(out / f"dev-{index}-{int(half)}.npz", trace=b[:, :, 2 * S :])
    return rows


def parked(w, half, out=None):
    b = pool(1, False, half).rollout(
        w, False, np.zeros((1, 6400, 4), "f"), np.zeros((1, 7), "f"), 6400, 0, False
    )[0]
    if out:
        np.savez_compressed(out / f"park-{int(half)}.npz", trace=b[:, 2 * S :])
    return dict(half=half, **metrics(b))


def summary(rows):
    complete = [r for r in rows if r["end"] == 1]
    return dict(
        batch=rows[0]["batch"],
        half=rows[0]["half"],
        standing=sum(r["case"] < 8 for r in complete),
        pushed=sum(r["case"] >= 8 for r in complete),
        passed=sum(r["ball_mm"] < 10 for r in complete),
        rim=sum(r["end"] == 4 for r in rows),
        tilt=sum(r["end"] == 2 for r in rows),
        seconds=np.mean([r["duration"] for r in rows]),
        rms_all=np.mean([r["ball_mm"] for r in rows]),
        rms_finished=np.mean([r["ball_mm"] for r in complete]) if complete else None,
        worst=max(r["ball_mm"] for r in rows),
    )


def train(z):
    z.mkdir()
    init()
    agent = PPO()
    batch = pool()
    dev = pool(train=False)
    cases = np.zeros((N, 7), "f")
    rng = np.random.default_rng(SEED)
    write(
        z / "plan.tsv",
        [dict(zip(["id", "tilt_deg", "x", "y", "force_x", "force_y", "onset_s"], r)) for r in plan()],
    )
    rows, curve, updates = [], [], []

    def score(i, w, half=False):
        tests = evaluate(pool(train=False, half=True) if half else dev, w, i, half, z)
        rows.extend(tests)
        result = summary(tests)
        curve.append(result)
        print(json.dumps(result, default=lambda x: x.item()), flush=True)
        return result

    score(-1, np.zeros_like(agent.actor.flat()))
    score(0, agent.actor.flat())
    soft = True
    start = time.monotonic()
    age = np.zeros(N, int)
    count = np.zeros(N, int)
    rim = np.zeros(N, bool)
    with (z / "episodes.tsv").open("x") as events:
        print("seed\tbatch\tsteps\tend\trim", file=events)
        for j in range(1, BATCHES + 1):
            d = min(1.0, j / 1500)
            noise = rng.standard_normal((N, T, 4), dtype="f") * agent.actor.std().detach().cpu().numpy()
            w = agent.actor.flat()
            begin = time.monotonic()
            data = batch.rollout(w, False, noise, cases, 500, d, soft)
            sampling = time.monotonic() - begin
            result = agent.update(data)
            m = data[:, :, 2 * S + 8 :]
            assert (m[:, :, 0] > 0).all()
            for i, lane in enumerate(m):
                k = 0
                for stop in np.flatnonzero(lane[:, 1]):
                    hit = bool(rim[i] or np.any(lane[k : stop + 1, 10]))
                    print(
                        SEED + i + N * count[i],
                        j,
                        age[i] + stop + 1 - k,
                        int(lane[stop, 1]),
                        int(hit),
                        file=events,
                        sep="\t",
                    )
                    k = stop + 1
                    count[i] += 1
                    age[i] = 0
                    rim[i] = False
                age[i] += T - k
                rim[i] |= np.any(lane[k:, 10])
            updates.append(
                dict(
                    batch=j,
                    soft=soft,
                    difficulty=d,
                    sample_s=sampling,
                    elapsed=time.monotonic() - start,
                    ended=int((m[:, :, 1] > 0).sum()),
                    finished=int((m[:, :, 1] == 1).sum()),
                    rim_steps=int((m[:, :, 10] > 0).sum()),
                    **result,
                )
            )
            if j % 100 == 0:
                w = agent.actor.flat()
                np.save(z / f"actor-{j}.npy", w)
                report = score(j, w)
                write(z / f"chunk-{j}.tsv", updates[-100:])
                events.flush()
                if report["standing"] == 8 or j >= 1500:
                    soft = False
    write(z / "updates.tsv", updates)
    score(BATCHES, w, True)
    write(z / "dev.tsv", rows)
    write(z / "curve.tsv", curve)
    write(z / "park.tsv", [parked(w, h, z) for h in (False, True)])
    print("total seconds", time.monotonic() - start, "episodes", count.sum())


if __name__ == "__main__":
    train(Path(sys.argv[1]))
