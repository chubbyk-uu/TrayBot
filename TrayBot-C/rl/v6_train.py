"""配对训练，固定末批。Actor 与 Critic 不共享参数。"""

from v6_pool import cases
from v6 import run
from v6_net import Actor, log_ratio
from v6_reward import rewards
from v5_reward import critic_input, discount, GAMMA
from v5_net import init, Critic, tensor
from v5 import manifest
from e6 import check, write
import json
import time
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import torch

SEEDS = (103000000, 103100000, 103200000)
MODES = ("zero", "warm")
BUDGET = 32


class Agent:
    def __init__(self, seed, mode, hz):
        d = self.device = init(seed)
        self.hz = hz
        self.mode = mode
        self.net = Actor().to(d)
        self.value = Critic().to(d)
        self.opt = torch.optim.Adam(
            [
                dict(params=self.net.net.parameters(), lr=0.00012),
                dict(params=self.net.skip.parameters(), lr=0.001),
            ],
            fused=d == "cuda",
        )
        self.vo = torch.optim.Adam(self.value.parameters(), lr=0.0006, fused=d == "cuda")

    def distill(self, data):
        d = self.device
        x = tensor(data, d)
        opt = torch.optim.Adam(
            [
                dict(params=self.net.net.parameters(), lr=0.002),
                dict(params=self.net.skip.parameters(), lr=0.015),
            ],
            fused=d == "cuda",
        )
        for epoch in range(36):
            if epoch in (24, 32):
                for group in opt.param_groups:
                    group["lr"] *= 0.25
            for idx in torch.randperm(len(x), device=d).split(4096):
                z = x[idx]
                u = self.net(z[:, :48])
                loss = (
                    torch.nn.functional.smooth_l1_loss(u.tanh(), z[:, 48:], beta=0.03)
                    + 1e-4 * u.square().mean()
                )
                opt.zero_grad(set_to_none=True)
                loss.backward()
                opt.step()
        return loss.item()

    def prepare(self, step):
        early = self.mode == "zero" and step < 16
        self.opt.param_groups[0]["lr"] = 0 if early else 0.00012
        self.opt.param_groups[1]["lr"] = 0.024 if early else 0.001
        self.std = np.array([0.06, 0.045, 0.105 if early else 0.032, 0.105 if early else 0.032], "f")

    def learn(self, b, seed):
        gamma = np.array(GAMMA) ** (100 / self.hz)
        sigma = tensor(self.std, self.device)
        d = self.device
        a = b.data
        mask = b.valid
        r = rewards(b)
        x = tensor(critic_input(a)[mask], d)
        y = tensor(discount(r, gamma)[mask], d)
        v = np.zeros_like(r)
        with torch.no_grad():
            v[mask] = self.value(x).cpu().numpy()
        delta = r - v
        delta[:, :-1] += v[:, 1:] * np.asarray(gamma, "f")
        adv = discount(delta, gamma * 0.965 ** (100 / self.hz))
        idx = mask
        check(idx.any(), "无决策")
        task, risk = adv[idx].T
        # Never standardize risk with a batch statistic.
        advantage = tensor((task - task.mean()) / max(task.std(), 1e-6) + risk / 10, d)
        z = tensor(a[idx], d)
        gen = torch.Generator(device=d).manual_seed(seed)
        history = []
        for k in range(4):
            for j in torch.randperm(len(x), generator=gen, device=d).chunk(4):
                loss = self.value.loss(x[j], y[j])
                self.vo.zero_grad(set_to_none=True)
                loss.sum().backward()
                grad = self.value.head.weight.grad.norm(dim=1).detach()
                history.append(torch.cat([loss.detach(), grad]))
                torch.nn.utils.clip_grad_norm_(self.value.parameters(), 1.0)
                self.vo.step()
            # Four equal-sized minibatches in either arm.
            for j in torch.randperm(len(z), generator=gen, device=d).chunk(4):
                u = z[j]
                mu = self.net(u[:, :48])
                ratio = log_ratio(u, mu, sigma).exp()
                obj = torch.minimum(ratio * advantage[j], ratio.clamp(0.8, 1.2) * advantage[j])
                p = -obj.mean() + 0.025 * mu.square().mean()
                self.opt.zero_grad(set_to_none=True)
                p.backward()
                torch.nn.utils.clip_grad_norm_(self.net.parameters(), 0.5)
                self.opt.step()
            with torch.no_grad():
                mean = self.net(z[:, :48])
                kl = (((mean - z[:, 88:92]) / sigma) ** 2).sum(-1).mean() / 2
            if kl.item() > 0.015:
                break
        loss0, loss1, g0, g1 = torch.stack(history).mean(0).cpu().tolist()
        out = dict(
            mode=self.mode,
            seed=seed,
            steps=len(x),
            used=len(z),
            task=float(r[:, :, 0].sum(1).mean()),
            risk=float(r[:, :, 1].sum(1).mean()),
            passed=sum(q["pass"] for q in b.rows),
            failed=sum(q["end"] != "time" for q in b.rows),
            kl=kl.item(),
            epochs=k + 1,
            task_loss=loss0,
            risk_loss=loss1,
            task_grad=g0,
            risk_grad=g1,
            mean_rms=mean.square().mean().sqrt().item(),
            task_sd=float(task.std()),
            risk_sd=float(risk.std()),
        )
        check(all(np.isfinite(v) for v in list(out.values())[1:]), out)
        return out


def train(root, hz, seed):
    out = root / f"{hz}-{seed}"
    out.mkdir()
    start = time.monotonic()
    agents = [Agent(seed, m, hz) for m in MODES]
    teacher = np.load(root / f"demo{hz}.npy")
    loss = agents[1].distill(teacher)
    np.save(out / "bc.npy", agents[1].net.flat())
    print(hz, seed, agents[0].device, loss, time.monotonic() - start, flush=True)
    plan = cases(seed, BUDGET * 12)
    manifest(out / "train.jsonl", plan)
    logs = []
    with ThreadPoolExecutor(2) as ex, (out / "rows.jsonl").open("x") as f:
        for step in range(BUDGET):
            part = plan[12 * step : 12 * (step + 1)]
            noise = np.random.default_rng(seed + 20000 + step).standard_normal((12, 16 * hz, 4), dtype="f")
            calls = []
            for agent in agents:
                agent.prepare(step)
                calls.append(ex.submit(run, part, hz, agent.net.flat(), noise * agent.std, jobs=12))
            for agent, job in zip(agents, calls, strict=True):
                b = job.result()
                row = agent.learn(b, seed + step)
                pos, vel = agent.net.flat()[-2:]
                logs.append(
                    dict(
                        hz=hz,
                        run=seed,
                        batch=step + 1,
                        elapsed=time.monotonic() - start,
                        position=pos,
                        velocity=vel,
                        **row,
                    )
                )
                print(json.dumps(dict(mode=agent.mode, batch=step + 1, rows=b.rows)), file=f)
                if (step + 1) % 8 == 0:
                    np.save(out / f"{agent.mode}-{step + 1}.npy", agent.net.flat())
                for i, w in enumerate(b.rows):
                    if w["end"] != "time":
                        n = w["decisions"]
                        np.savez_compressed(
                            out / f"{agent.mode}-{part[i]['spec']['seed']}.npz",
                            samples=b.data[i, max(0, n - hz) : n],
                        )
    write(out / "updates.tsv", logs)
    for row in logs[-2:]:
        print(
            row["mode"],
            row["position"],
            row["velocity"],
            row["passed"],
            row["failed"],
            round(row["elapsed"]),
            flush=True,
        )


if __name__ == "__main__":
    for seed in SEEDS:
        for hz in (50, 100):
            if not (Path(sys.argv[1]) / f"{hz}-{seed}" / "updates.tsv").exists():
                train(Path(sys.argv[1]), hz, seed)
