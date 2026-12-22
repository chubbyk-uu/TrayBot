"""固定 3×64 批。两个分支共用初始权重、工况、噪声、优化预算和全局时钟。"""

import sys, time, json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import torch
from e6 import check, REF, write
from v5 import rollout, manifest
from v5_reward import critic_input, rewards, discount, GAMMA
from v5_net import init, Critic, Actor, tensor, log_ratio
from v5_pool import pool

SEEDS = (75000000, 75100000, 75200000)
MODES = ("active", "gated")
BUDGET = 64
SIGMA = 0.2


class Agent:
    def __init__(self, seed, mode):
        d = self.device = init(seed)
        self.mode = mode
        self.net = Actor().to(d)
        self.value = Critic().to(d)
        self.value.load_state_dict(torch.load(REF / "rl-v5/critic.pt", map_location=d, weights_only=True))
        self.opt = torch.optim.Adam(self.net.parameters(), lr=0.00035, fused=d == "cuda")
        self.vo = torch.optim.Adam(self.value.parameters(), lr=0.00010, fused=d == "cuda")

    def learn(self, b, seed):
        d = self.device
        a = b.data
        mask = b.valid
        r = rewards(b)
        x = tensor(critic_input(a)[mask], d)
        y = tensor(discount(r)[mask], d)
        v = np.zeros_like(r)
        with torch.no_grad():
            v[mask] = self.value(x).cpu().numpy()
        delta = r - v
        delta[:, :-1] += v[:, 1:] * np.asarray(GAMMA, "f")
        adv = discount(delta, np.array(GAMMA) * 0.965)
        idx = mask if self.mode == "active" else (mask & (a[:, :, 41] > 0))
        check(idx.any(), "无门控样本")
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
                ratio = log_ratio(u, mu, SIGMA, 0.0).exp()
                obj = torch.minimum(ratio * advantage[j], ratio.clamp(0.8, 1.2) * advantage[j])
                p = -obj.mean() + 0.025 * mu.square().mean()
                self.opt.zero_grad(set_to_none=True)
                p.backward()
                torch.nn.utils.clip_grad_norm_(self.net.parameters(), 0.5)
                self.opt.step()
            with torch.no_grad():
                mean = self.net(z[:, :48])
                kl = ((mean - z[:, 88:91]) ** 2).sum(-1).mean() / (2 * SIGMA**2)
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
            anchor_rms=mean.square().mean().sqrt().item(),
            task_sd=float(task.std()),
            risk_sd=float(risk.std()),
        )
        check(all(np.isfinite(v) for v in list(out.values())[1:]), out)
        return out


def train(out, budget=BUDGET):
    out.mkdir()
    start = time.monotonic()
    logs = []
    for seed in SEEDS:
        agents = [Agent(seed, m) for m in MODES]
        plan = pool(seed, budget * 12)
        manifest(out / f"{seed}.jsonl", plan)
        with ThreadPoolExecutor(2) as executor, (out / f"{seed}-rows.jsonl").open("x") as f:
            for step in range(budget):
                cases = plan[step * 12 : step * 12 + 12]
                noise_seed = seed + 20000 + step
                calls = [
                    executor.submit(
                        rollout,
                        cases,
                        agent.mode,
                        weights=agent.net.flat(),
                        sigma=SIGMA,
                        seed=noise_seed,
                        jobs=12,
                    )
                    for agent in agents
                ]
                for agent, job in zip(agents, calls, strict=True):
                    b = job.result()
                    row = agent.learn(b, seed + step)
                    logs.append(dict(run=seed, batch=step + 1, elapsed=time.monotonic() - start, **row))
                    print(json.dumps(dict(mode=agent.mode, batch=step + 1, rows=b.rows)), file=f)
                    if step == 0 or (step + 1) % 16 == 0 or step + 1 == budget:
                        np.save(out / f"{seed}-{agent.mode}-{step + 1}.npy", agent.net.flat())
                    for i, w in enumerate(b.rows):
                        if w["end"] != "time":
                            n = w["decisions"]
                            np.savez_compressed(
                                out / f"{agent.mode}-{cases[i]['spec']['seed']}.npz",
                                samples=b.data[i, max(0, n - 100) : n],
                            )
        print(seed, round(time.monotonic() - start), logs[-1]["anchor_rms"], flush=True)
    write(out / "updates.tsv", logs)


if __name__ == "__main__":
    train(Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else BUDGET)
