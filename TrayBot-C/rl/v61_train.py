"""从 V6 第 16 批出发。固定预算，不从正式评测回选。"""

from pathlib import Path
import json, sys, time
import numpy as np
import torch
from e6 import check, write
from v5_net import init, tensor
from v5_reward import discount
from v61 import plan, run, visible
from v61_net import Actor, Value, value_input, explore, ratio_log
from v61_reward import rewards, gamma, advantage

SEEDS = (123000000, 123100000, 123200000)
BUDGET = 300


class Agent:
    def __init__(self, root, hz, seed, l2):
        d = self.d = init(seed)
        self.net = Actor(hz).to(d)
        self.critic = Value().to(d)
        self.critic.load_state_dict(
            torch.load(root / "warm" / f"critic{hz}.pt", weights_only=True, map_location=d)
        )
        self.opt = torch.optim.Adam(self.net.parameters(), lr=4e-5, fused=d == "cuda")
        self.vo = torch.optim.Adam(self.critic.parameters(), lr=1e-4, fused=d == "cuda")
        self.l2 = l2

    def update(self, b, seed, shift, std):
        d = self.d
        mask = b.valid
        a = b.data[mask]
        g = gamma(b.hz)
        r = rewards(b)
        x = tensor(value_input(a), d)
        y = tensor(discount(r, g)[mask], d)
        v = np.zeros_like(r)
        with torch.no_grad():
            v[mask] = self.critic(x).cpu().numpy()
        delta = r - v
        delta[:, :-1] += v[:, 1:] * g
        adv = discount(delta, g * 0.965 ** (100 / b.hz))
        # No gradient at a closed equilibrium gate, and no effect after termination.
        remaining = (
            np.array([q["duration_s"] for q in b.rows])[:, None] - np.arange(mask.shape[1])[None, :] / b.hz
        )
        use = (remaining[mask] > 0.0100001) & (a[:, 138] > 0.001)
        task, risk = adv[mask][use].T
        check(len(task) > 0, "无有效动作")
        weight = tensor(advantage(task, risk), d)
        inputs = tensor(visible(a[use]), d)
        old, raw, block, sigma = [
            tensor(z, d) for z in (a[use, 88:92], a[use, 92:96], shift[mask][use], std)
        ]
        gen = torch.Generator(device=d).manual_seed(seed)
        metrics = []
        rate = self.opt.param_groups[0]["lr"]
        for epoch in range(4):
            for j in torch.randperm(len(x), generator=gen, device=d).chunk(4):
                loss = self.critic.loss(x[j], y[j])
                self.vo.zero_grad(set_to_none=True)
                loss.sum().backward()
                grad = self.critic.head.weight.grad.norm(dim=1).detach()
                metrics.append(torch.cat([loss.detach(), grad]))
                torch.nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
                self.vo.step()
            for j in torch.randperm(len(inputs), generator=gen, device=d).chunk(4):
                mu = self.net(inputs[j])
                ratio = ratio_log(mu, old[j], raw[j], block[j], sigma).exp()
                obj = torch.minimum(ratio * weight[j], ratio.clamp(0.8, 1.2) * weight[j])
                policy = -obj.mean() + self.l2 * mu.square().mean()
                self.opt.zero_grad(set_to_none=True)
                policy.backward()
                torch.nn.utils.clip_grad_norm_(self.net.parameters(), 0.5)
                self.opt.step()
            with torch.no_grad():
                m = self.net(inputs)
                kl = 0.5 * ((m - old) / sigma).square().sum(-1).mean().item()
            if kl > 0.015:
                break
        self.opt.param_groups[0]["lr"] = np.clip(
            rate * (0.77 if kl > 0.022 else 1.1 if kl < 0.004 else 1), 5e-6, 1e-4
        ).item()
        l0, l1, g0, g1 = torch.stack(metrics).mean(0).cpu().tolist()
        row = dict(
            steps=len(x),
            used=len(inputs),
            task=r[:, :, 0].sum(1).mean().item(),
            risk=r[:, :, 1].sum(1).mean().item(),
            failed=sum(q["end"] != "time" for q in b.rows),
            road_pass=sum(q["pass"] for q in b.rows[6:]),
            sim_s=sum(q["duration_s"] for q in b.rows),
            epochs=epoch + 1,
            lr=rate,
            kl=kl,
            mean_rms=m.square().mean().sqrt().item(),
            task_loss=l0,
            risk_loss=l1,
            task_grad=g0,
            risk_grad=g1,
        )
        check(np.isfinite(list(row.values())).all(), row)
        return row


def train(root, seed, hz, budget, l2):
    out = root / f"{hz}-{seed}-{'l2' if l2 else 'free'}"
    if (out / "updates.tsv").exists():
        return
    out.mkdir()
    start = time.monotonic()
    agent = Agent(root, hz, seed, l2)
    logs = []
    with (out / "cases.jsonl").open("x") as f:
        for step in range(budget):
            cases = plan(seed + 24 * step)
            noise, shift, std = explore(24, hz, seed + 50000 + step)
            before = time.monotonic()
            b = run(cases, hz, agent.net.flat(), noise)
            sample_s = time.monotonic() - before
            row = agent.update(b, seed + step, shift, std)
            logs.append(
                dict(
                    seed=seed,
                    hz=hz,
                    l2=l2,
                    batch=step + 1,
                    sample_s=sample_s,
                    elapsed=time.monotonic() - start,
                    **row,
                )
            )
            print(json.dumps(dict(batch=step + 1, results=b.rows, metrics=logs[-1])), file=f, flush=True)
            if (step + 1) % 50 == 0 or step + 1 == budget:
                np.save(out / f"policy-{step + 1}.npy", agent.net.flat())
                print(
                    hz, seed, step + 1, round(logs[-1]["elapsed"]), row["kl"], row["mean_rms"], flush=True
                )
            # The final second contains the first failure. Keep one example per
            # cause and terrain per checkpoint interval, all case metrics stay.
            for i, r in enumerate(b.rows):
                if r["end"] != "time":
                    file = out / f"{step // 50}-{r['id'].split('/')[0]}-{r['end']}.npz"
                    if not file.exists():
                        n = r["decisions"]
                        np.savez_compressed(file, case=r["id"], samples=b.data[i, max(0, n - hz) : n])
    write(out / "updates.tsv", logs)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    if sys.argv[2] == "screen":
        for l2 in (0.0, 0.025):
            train(root, 122500000, 50, 16, l2)
    else:
        for seed in SEEDS:
            train(root, seed, int(sys.argv[2]), BUDGET, 0.0)
