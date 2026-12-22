"""冻结学生的连续驾驶纠偏试验。只采新随机指令，评估时移除教师。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import sys
import time
import numpy as np
import torch
from torch.nn.functional import smooth_l1_loss
from e6 import native, ROOT, load_plan, normalize
from manual import run, write, check, evaluate, frozen, policies, fingerprint
from torque_noise import TorqueNoise
from v4 import actor, baseline, roll
from bc_data import plan


def draw(seed, sport, seconds=24):
    rng = np.random.default_rng(seed)
    cmd = np.zeros((100 * seconds, 2))
    i = rng.integers(60, 250)
    while i < len(cmd) - 450:
        n = int(rng.integers(45, 345))
        v, w = rng.uniform(-1, 1, 2)
        if rng.random() < 0.45:
            v = abs(v)
        if rng.random() < 0.2:
            v = 0
        if rng.random() < 0.25:
            w = 0
        cmd[i : min(len(cmd) - 450, i + n)] = [v, w]
        i += n
    return cmd * ([1.9, 2.0] if sport else [1.2, 0.6])


def collect(w, round_id, out):
    def one(i):
        seed = 82000000 + round_id * 1000 + i
        sport = i % 2 == 0
        c = dict(id=str(seed), seed=seed, sport=sport, arena=False)
        cmd = draw(seed, sport)
        teach = round_id == 0
        m, x, s = run(c, ("student", w), cmd=cmd, enhanced=True, collect=True, mask=15 if teach else 0)
        keep = s[:, -1] > 0
        if m["end"] != "time":
            keep[-60:] = False
        # Exclude states far outside the support of the expert's training targets.
        keep &= np.linalg.norm(x[::5, 2:4], axis=1) < 0.10
        return dict(
            **c,
            sha256=fingerprint(cmd),
            expert=teach,
            end=m["end"],
            seconds=m["duration_s"],
            ticks=len(s),
            kept=int(keep.sum()),
        ), s[keep, :-1].copy()

    with ThreadPoolExecutor(14) as ex:
        rows, pool = zip(*ex.map(one, range(48)), strict=True)
    check(not {r["sha256"] for r in rows} & {r["sha256"] for r in frozen()}, "输入重复")
    write(out / f"rollout-{round_id}.tsv", rows)
    return np.concatenate(pool)


def road_memory(w, device, scale):
    """只复用原 BC 训练清单。动作取冻结学生在自己轨迹上的无噪声输出。"""
    cases = plan("train", 2)
    states = []
    for start in (0, 24):
        b = roll(cases[start : start + 24], w, np.random.default_rng(0), 0, jobs=14)
        for x, y, n in zip(b.states, b.mu, b.lengths, strict=True):
            states.append(np.column_stack((x[:n, :285], np.tanh(y[:n]))))
    memory = torch.from_numpy(np.concatenate(states)).to(device)
    memory[:, 285:] *= scale
    return memory


def train(out, replay):
    out.mkdir()
    start = time.monotonic()
    torch.use_deterministic_algorithms(True)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    seed = 82000199
    torch.manual_seed(seed)
    w = baseline()
    net = actor(w, device)
    noise = TorqueNoise("noise", seed, device)
    opt = torch.optim.Adam(net.parameters(), lr=1.0e-4)
    scale = torch.tensor([8.0, 8.0, 4.0, 4.0], device=device)
    memory = road_memory(w, device, scale) if replay else None
    archive = []
    stats = []
    for r in range(3):
        archive.append(torch.from_numpy(collect(w, r, out)).to(device))
        data = torch.cat(archive)
        for i in range(480):
            a = data[torch.randint(len(data), (1024,), device=device)]
            if memory is not None:
                a[512:] = memory[torch.randint(len(memory), (512,), device=device)]
            x = noise.shift(a[:, :285], noise.draw(len(a))[0])
            mu = net.mean(x)
            loss = smooth_l1_loss(mu.tanh(), a[:, 285:] / scale, beta=0.05) + 1.0e-4 * mu.square().mean()
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            if i % 40 == 39:
                stats.append(
                    dict(
                        round=r,
                        step=i + 1,
                        samples=len(data),
                        loss=loss.item(),
                        elapsed=time.monotonic() - start,
                        device=device,
                    )
                )
        w = net.export()
        np.savez(out / f"policy-{r}.npz", weights=w, hz=200, ema=True)
    write(out / "loss.tsv", stats)
    print(stats[-1])


def test(out, dest):
    arms = {f"round-{r}": ("student", np.load(out / f"policy-{r}.npz")["weights"]) for r in range(3)}
    evaluate(dest, frozen(), arms, enhanced=True)
    rows = []
    plan = load_plan()
    for label, (_, w) in dict(arms, dagger=policies()["dagger"]).items():
        for half in [False, True]:
            for i in (0, 24):
                cases = plan[i : i + 24]
                specs = [dict(normalize(c), half=half) for c in cases]
                raw, _, _ = native.e6(str(ROOT), json.dumps(specs), "student", w, 14, 1, False)
                for c, r in zip(cases, json.loads(raw), strict=True):
                    check(r["valid"] and r["end"] != "numeric", c["id"])
                    rows.append(
                        dict(
                            model=label,
                            half=half,
                            id=c["id"],
                            passed=r["pass"],
                            end=r["end"],
                            ball=r["ball_rms_mm"],
                            peak=r["ball_peak_mm"],
                        )
                    )
    write(dest / "roads.tsv", rows)


if __name__ == "__main__":
    train(Path(sys.argv[1]), "--replay" in sys.argv)
    test(Path(sys.argv[1]), Path(sys.argv[2]))
