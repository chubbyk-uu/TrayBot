"""驾驶回归 manual-1。指令只在到达后进入 100 Hz 外环。"""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from e6 import REF, ROOT, check, digest, native, weights, write

HOME = REF / "manual-1"
KINDS = ("start", "reverse", "turn", "mixed")


def cases(first=81000000, repeats=4):
    result = [
        dict(id="stick", kind="stick", seconds=60, seed=0, sport=False, arena=True),
        dict(id="sport-log", kind="sport", seconds=90, seed=0, sport=True, arena=False),
    ]
    for j, k in enumerate([*KINDS, "sport", "long", "idle"]):
        for i in range(repeats if k in KINDS else 3 if k == "sport" else 2 if k == "long" else 1):
            result.append(
                dict(
                    id=f"{k}-{i}",
                    kind="mixed" if k in ("sport", "long") else k,
                    seconds=128 if k in ("long", "idle") else 32,
                    seed=first + 100 * j + i,
                    sport=k == "sport",
                    arena=False,
                )
            )
    return result


def commands(c):
    n = c["seconds"] * 100
    cmd = np.zeros((n, 2))
    if c["kind"] in ("stick", "sport"):
        src = REF / ("drive-dagger" if c["kind"] == "stick" else "sport") / "inputs.csv"
        a = np.loadtxt(src, delimiter=",", skiprows=1)
        check((a[:, 2] == 0).all() and (np.diff(a[:, 0]) >= 0).all(), src)
        idx = np.searchsorted(a[:, 0], np.arange(n) * 10000, side="right") - 1
        cmd[idx >= 0] = a[idx[idx >= 0], 3:5]
        return cmd
    if c["kind"] == "idle":
        return cmd
    rng = np.random.default_rng(c["seed"])
    i = 200
    j = 0
    while i < n - 600:
        speed = rng.uniform(0.35, 1)
        yaw = rng.uniform(0.3, 1) * (-1) ** j
        length = int(rng.integers(75, 310))
        if c["kind"] == "start":
            speed = speed if j % 2 == 0 else 0.0
            yaw = 0.0
            length = int(rng.integers(235, 420))
        elif c["kind"] == "reverse":
            speed *= (-1) ** j
            yaw = 0.0
            length = int(rng.integers(355, 530))
        elif c["kind"] == "turn":
            speed = 0.65
        else:
            speed *= -1 if j % 4 == 2 else 1
            if j % 6 == 4:
                speed = yaw = 0.0
        cmd[i : min(i + length, n - 600)] = [speed, yaw]
        j += 1
        i += length
    return cmd * ([1.9, 2.0] if c["sport"] else [1.2, 0.6])


def fingerprint(a):
    return hashlib.sha256(a.astype("<f8").tobytes()).hexdigest()


def freeze(out):
    out.mkdir()
    plan = [dict(c, sha256=fingerprint(commands(c))) for c in cases()]
    check(len(set(c["sha256"] for c in plan)) == len(plan), "重复工况")
    write_plan(out / "plan.jsonl", plan)
    print(len(plan), sum(c["seconds"] for c in plan))


def write_plan(path, plan):
    with path.open("x") as f:
        for c in plan:
            print(json.dumps(c, sort_keys=True), file=f)


def frozen():
    plan = list(map(json.loads, (HOME / "plan.jsonl").read_text().splitlines()))
    for c in plan:
        check(c["sha256"] == fingerprint(commands(c)), c["id"])
    return plan


def policies():
    arms = {
        k: (k if k in ("classical", "mpc", "mpc21", "gate") else "student", weights(k))
        for k in ("classical", "mpc", "mpc21", "gate", "bc", "seed1", "dagger", "seed3", "ppo")
    }
    for line in (REF / "rl-v5/SHA256SUMS").read_text().splitlines():
        sha, f = line.split()
        if f.endswith("-64.npy"):
            p = REF / "rl-v5" / f
            check(digest(p) == sha, f)
            arms[f[:-7]] = (f.split("-")[1], np.load(p))
    check(len(arms) == 15, "模型缺失")
    return arms


def run(c, policy, half=False, cmd=None, **options):
    arm, w = policy
    if cmd is None:
        cmd = commands(c)
    raw, x, s = native.manual(
        str(ROOT),
        arm,
        w,
        cmd,
        c["arena"],
        half,
        json.dumps(dict(sport=c["sport"], seed=c["seed"], **options)),
    )
    m = json.loads(raw)
    n = (m["counts"]["physics"] + int(half)) // (1 + int(half))
    check(m["valid"] and m["end"] != "numeric" and np.isfinite(x[:n]).all(), c["id"])
    return m, x[:n], s[: (n + 4) // 5]


def bands(a):
    # Worst four-second Hann window. Include the last window even after early failure.
    n = min(4000, len(a))
    if n < 1000:
        return [None] * 5
    win = np.hanning(n)
    hz = np.fft.rfftfreq(n, 0.001)
    mx = np.zeros(5)
    for t in range(0, len(a) - n + 1000, 1000):
        x = a[min(t, len(a) - n) : min(t, len(a) - n) + n]
        power = abs(np.fft.rfft((x - x.mean(0)) * win[:, None], axis=0)) ** 2 * 2 / (n * win.dot(win))
        power[0] *= 0.5
        if not n % 2:
            power[-1] *= 0.5
        for j, (lo, hi) in enumerate([(0, 0.5), (0.5, 3), (3, 30), (30, 100), (100, 500)]):
            idx = (hz >= lo if j < 4 else hz > lo) & (hz < hi if j < 3 else hz <= hi)
            mx[j] = max(mx[j], power[idx].sum(0).max())
    return np.sqrt(mx)


def measure(c, arm, half, m, x, cmd=None):
    if cmd is None:
        cmd = commands(c)
    v = x[:, 6:8]
    speed, yaw = abs(v - x[:, 8:10]).mean(0)
    raw_v, raw_w = abs(v - cmd.repeat(10, 0)[: len(x)]).mean(0)
    stop = abs(v[-1000:, 0]).mean() if m["end"] == "time" and not np.any(cmd[-100:]) else None
    drift = np.linalg.norm(x[-1, 10:12] - x[-min(len(x), 4000), 10:12]) if stop is not None else None
    low = bands(np.rad2deg(x[:, :2]))
    torque = bands(x[:, 14:18])
    issues = []
    if m["end"] != "time":
        issues.append(m["end"])
    for key, value, limit in [
        ("ball", m["ball_rms_mm"], 30),
        ("peak", m["ball_peak_mm"], 100),
        ("speed", speed, 0.10),
        ("yaw", yaw, 0.10),
        ("stop", stop, 0.05),
    ]:
        if value is not None and value > limit:
            issues.append(key)
    return dict(
        case=c["id"],
        sport=c["sport"],
        arm=arm,
        half=half,
        end=m["end"],
        seconds=m["duration_s"],
        issues="|".join(issues),
        ball=m["ball_rms_mm"],
        peak=m["ball_peak_mm"],
        speed=speed,
        yaw=yaw,
        raw_v=raw_v,
        raw_w=raw_w,
        stop=stop,
        drift4=drift,
        net=np.linalg.norm(x[-1, 10:12]),
        **{
            f"{name}{i}": v
            for name, arr in [("angle", low), ("torque", torque)]
            for i, v in enumerate(arr)
        },
        passed=not issues,
    )


def evaluate(out, plan, arms, halves=(False, True), jobs=14, *, enhanced=False):
    out.mkdir()

    def trial(job):
        c, label, h = job
        m, x, _ = run(c, arms[label], h, enhanced=enhanced)
        row = measure(c, label, h, m, x)
        if row["issues"]:
            t = np.flatnonzero(np.linalg.norm(x[:, 2:4], axis=1) > 0.03)
            first = t[0] if len(t) else len(x) - 1
            i = max(0, first - 1000)
            np.savez_compressed(
                out / f"{label}-{c['id']}-{int(h)}.npz", ms=i, trace=x[i : first + 1500 : 5].astype("f")
            )
        return row

    with ThreadPoolExecutor(jobs) as exe:
        rows = list(exe.map(trial, [(c, l, h) for h in halves for c in plan for l in arms]))
    write(out / "scores.tsv", rows)
    for label in arms:
        print(
            label,
            *[
                sum(
                    r["passed"]
                    for r in rows
                    if r["arm"] == label and r["half"] == h and r["sport"] == sp
                )
                for h in halves
                for sp in (False, True)
            ],
        )


if __name__ == "__main__":
    dest = Path(sys.argv[2])
    if sys.argv[1] == "freeze":
        freeze(dest)
    elif sys.argv[1] == "eval":
        evaluate(dest, frozen(), policies())
    elif sys.argv[1] == "aligned":
        evaluate(
            dest, frozen(), {k: v for k, v in policies().items() if v[0] == "student"}, enhanced=True
        )
    else:
        raise SystemExit("freeze | eval | aligned")
