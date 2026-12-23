"""冻结后对所有种子复核半步长、驻车和同状态下神经网络改变的参考量。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from e6 import check, read, write, FIELDS
from v5 import batches
from v6_pool import cases
from v61 import pd, run
from v61_net import Actor
from v61_dev import DEV
from v61_train import SEEDS, BUDGET
from manual import commands, frozen, measure, run as drive
from v41_idle import measure as rest


def compare(r, samples, w, hz):
    a = samples[: r["decisions"]]
    t = np.arange(len(a)) / hz
    start = r["road"]["entry_s"]
    fixed = np.zeros((len(a), 4))
    fixed[:, 2:] = np.tanh(w[-2] * a[:, 19:21] + w[-1] * a[:, 21:23])
    delta = (a[:, 96:100] - fixed) * [0.35, 0.08, 0.16, 0.16]
    for name, mask in [
        ("idle", t < 0.5),
        ("entry", (t >= start) & (t < start + 0.8) if start is not None else t < 0),
        ("stop", t >= 15),
    ]:
        if mask.any():
            rms = np.mean(delta[mask] ** 2, axis=0) ** 0.5
            yield dict(
                window=name,
                n=int(mask.sum()),
                gate=a[mask, 138].mean(),
                da=rms[0],
                dyaw=rms[1],
                pitch=rms[2],
                roll=rms[3],
            )


def spread(z):
    out = z / "spread"
    out.mkdir()
    source = z / "freeze"
    original = {
        (r["arm"], int(r["seed"]), r["id"]): r
        for r in read(source / "dev.tsv")
        if int(r["step"]) in (0, BUDGET)
    }
    jobs = []
    for hz in (50, 100):
        jobs.append((f"pd{hz}", hz, 0, Actor(hz).flat()))
        for seed in SEEDS:
            arm = f"rl{hz}"
            w = np.load(source / f"{arm}-{seed}.npy")
            check(np.array_equal(w[-2:], pd(hz)[-2:]), "初始反馈变化")
            jobs.append((arm, hz, seed, w))
    idle = next(c for c in frozen() if c["id"] == "idle-0")

    def park(job):
        arm, hz, seed, w, h = job
        cmd = commands(idle)
        m, x, _ = drive(idle, (f"v61-{hz}", w), h, cmd, enhanced=True)
        r = measure(idle, arm, h, m, x, cmd)
        s = rest(x[-24000:]) if r["end"] == "time" else {}
        return dict(
            arm=arm,
            seed=seed,
            half=h,
            end=r["end"],
            net_mm=1000 * r["net"],
            pitch=s.get("pitch"),
            roll=s.get("roll"),
            torque=s.get("torque"),
            ball=r["ball"],
        )

    with ThreadPoolExecutor(16) as ex:
        parked = list(ex.map(park, [(*j, h) for j in jobs for h in (False, True)]))
    write(out / "idle.tsv", parked)
    summary, results, actions = [], [], []
    for half in (False, True):
        plan = [dict(c, spec=dict(c["spec"], half=half)) for c in cases(DEV, 48)]
        for arm, hz, seed, w in jobs:
            key = dict(arm=arm, seed=seed, half=half)
            group = []
            for sub in batches(plan):
                b = run(sub, hz, w)
                for r, a in zip(b.rows, b.data, strict=True):
                    if not half:
                        expected = original[arm, seed, r["id"]]
                        for k in FIELDS:
                            check(expected[k] == ("" if r[k] is None else str(r[k])), (key, r["id"], k))
                    group.append(dict(**key, **{k: r[k] for k in FIELDS}))
                    if seed:
                        actions.extend(dict(**key, id=r["id"], **v) for v in compare(r, a, w, hz))
            results.extend(group)
            if not seed:
                base = group
            common = [(q, r) for q, r in zip(base, group, strict=True) if q["end"] == r["end"] == "time"]
            summary.append(
                dict(
                    **key,
                    passed=sum(r["pass"] for r in group),
                    complete=sum(r["end"] == "time" for r in group),
                    rescued=sum(not q["pass"] and r["pass"] for q, r in zip(base, group)),
                    lost=sum(q["pass"] and not r["pass"] for q, r in zip(base, group)),
                    common=len(common),
                    **{
                        name + k: np.mean([pair[i][k] for pair in common])
                        for i, name in enumerate(["base_", ""])
                        for k in ["ball_rms_mm", "ball_peak_mm", "speed_mae", "stop_mae"]
                    },
                )
            )
    write(out / "dev.tsv", results)
    write(out / "summary.tsv", summary)
    write(out / "actions.tsv", actions)
    print("开发场次、驻车、动作窗口", len(results), len(parked), len(actions))


if __name__ == "__main__":
    spread(Path(sys.argv[1]))
