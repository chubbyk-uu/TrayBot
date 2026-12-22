"""小规模端到端 PPO。两个实验的训练工况、探索抽样和初始权重完全配对。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
from pathlib import Path
import time

import numpy as np
import torch
import torch.nn.functional as F

from bc_data import plan, check_split
from e0 import new_run_target
from returns_v4 import rewards, gae
from v4 import OBS, STEPS, ROOT, actor, baseline, check, roll
from value_check import restore
from value_data import SIGMA
from value_v4 import SCALE, setup

SEED = 1400007
BETA = (0.0, 0.02)
BATCH = 2048
UPDATES = 100


def course():
    # 6 full episodes, 14 truncations. Keep longer episodes first for CPU scheduling.
    pool = plan("ppo", UPDATES * 2)
    result = []
    rng = np.random.default_rng(SEED)
    for j in range(UPDATES):
        group = pool[48 * j : 48 * (j + 1)]
        flat = [c for c in group if c["spec"]["kind"] == "flat" and "challenge" not in c["spec"]]
        terrain = [c for c in group if c not in flat]
        rng.shuffle(flat)
        rng.shuffle(terrain)
        chosen = flat[:6] + terrain[:14]
        assert len(chosen) == 20
        result.append((chosen, [STEPS] * 6 + rng.integers(1400, 1601, 14).tolist()))
    check_split([c for cases, _ in result for c in cases])
    return result


def kl(a, b, std):
    return 0.5 * ((a - b) / std).square().sum(-1)


def torque_mse(mean, anchor):
    # Difference between deterministic requests in N m, before the shared motor envelope.
    delta = mean.tanh() - anchor.tanh()
    return 16 * delta[..., :2].square().sum(-1) + 4 * delta[..., 2:].square().sum(-1)


def surrogate(action, mean, old, anchor, std, adv, beta, *, mse=False):
    # The same invertible tanh and torque scaling cancel in the probability ratio.
    ratio = (kl(action, old, std) - kl(action, mean, std)).exp()
    penalty = torque_mse(mean, anchor) if mse else kl(mean, anchor, std)
    return (-torch.minimum(ratio * adv, ratio.clamp(0.8, 1.2) * adv) + beta * penalty).mean()


class Agent:
    def __init__(self, w, beta, *, revised=False, sigma=SIGMA, seed=SEED):
        self.revised = revised
        self.seed = seed
        self.sigma = sigma
        self.net = actor(w, "cuda")
        self.base = actor(w, "cuda").requires_grad_(False)
        if revised:
            from critic_b import restore_dual

            self.value = restore_dual(ROOT / "reference/rl-e4b/A.pt")
        else:
            self.value = restore(ROOT / "reference/rl-e3/A.pt")
        self.opt = torch.optim.Adam(self.net.parameters(), lr=5e-5, fused=True)
        self.vopt = torch.optim.Adam(self.value.parameters(), lr=2e-4, fused=True)
        self.std = torch.tensor(sigma, device="cuda")
        self.beta = beta
        self.gen = torch.Generator(device="cuda").manual_seed(seed)
        self.w = w

    @torch.no_grad()
    def targets(self, b):
        n = b.lengths
        use = np.arange(STEPS)[None, :] < n[:, None]
        s = torch.from_numpy(b.states[:, :-1][use]).cuda()
        v = torch.cat([self.value(q) for q in s.split(8192)]).cpu().numpy()
        bootstrap = self.value(torch.from_numpy(b.states[np.arange(len(n)), n]).cuda()).cpu().numpy()
        if self.revised:
            from reward_b import split_rewards as scoring, advantage
        else:
            scoring, advantage = rewards, gae
        rw = scoring(b)
        a, y = [], []
        pos = 0
        for i, k in enumerate(n):
            ai, yi = advantage(
                rw[i, :k], np.concatenate((v[pos : pos + k], bootstrap[i : i + 1])), b.rows[i]["cut"]
            )
            a.append(ai)
            y.append(yi)
            pos += k
        adv = torch.from_numpy(np.concatenate(a)).cuda()
        target = torch.from_numpy(np.concatenate(y)).cuda()
        old = torch.from_numpy(b.mu[use]).cuda()
        action = torch.from_numpy(b.raw[use]).cuda()
        ref = torch.cat([self.base.mean(q[:, :OBS]) for q in s.split(8192)])
        return (
            s,
            old,
            action,
            ref,
            (adv - adv.mean()) / (adv.std() + 1e-8),
            target,
            float(rw.reshape(len(n), -1).sum(1).mean()),
        )

    @torch.no_grad()
    def divergence(self, s, old, ref):
        mean = torch.cat([self.net.mean(q[:, :OBS]) for q in s.split(8192)])
        return torch.stack((kl(mean, old, self.std).mean(), kl(mean, ref, self.std).mean())).tolist()

    def critic_loss(self, prediction, target):
        return F.smooth_l1_loss(prediction / SCALE, target / SCALE, beta=0.25)

    def update(self, b):
        s, old, u, ref, a, y, reward = self.targets(b)
        old_kl, anchor = self.divergence(s, old, ref)
        if old_kl > 1e-6:
            raise RuntimeError(f"原生均值和训练模型不一致 {old_kl}")
        lr = self.opt.param_groups[0]["lr"]
        accepted = retries = 0
        train_actor = True
        losses = []
        for _ in range(3):
            indices = torch.randperm(len(s), generator=self.gen, device="cuda").split(
                8192 if self.revised else BATCH
            )
            if train_actor:
                # Reject an excessive whole-epoch policy change, including Adam moments.
                backup = copy.deepcopy((self.net.state_dict(), self.opt.state_dict()))
                for attempt in range(5):
                    self.opt.param_groups[0]["lr"] = lr
                    for j in indices:
                        self.opt.zero_grad(set_to_none=True)
                        loss = surrogate(
                            u[j],
                            self.net.mean(s[j, :OBS]),
                            old[j],
                            ref[j],
                            self.std,
                            a[j],
                            self.beta,
                            mse=self.revised,
                        )
                        loss.backward()
                        torch.nn.utils.clip_grad_norm_(self.net.parameters(), 0.5, error_if_nonfinite=True)
                        self.opt.step()
                    trial, k = self.divergence(s, old, ref)
                    if trial <= (0.02 if self.revised else 0.015):
                        accepted += 1
                        old_kl, anchor = trial, k
                        train_actor = trial < 0.01
                        break
                    self.net.load_state_dict(backup[0])
                    self.opt.load_state_dict(copy.deepcopy(backup[1]))
                    retries += 1
                    lr *= 0.6 if self.revised else 0.4
                else:
                    train_actor = False
            for j in indices:
                self.vopt.zero_grad(set_to_none=True)
                loss = self.critic_loss(self.value(s[j]), y[j])
                loss.backward()
                torch.nn.utils.clip_grad_norm_(self.value.parameters(), 1.0, error_if_nonfinite=True)
                self.vopt.step()
                losses.append(loss.detach())
        factor = 1.1 if old_kl < 0.005 else 0.9 if old_kl > 0.012 else 1.0
        self.opt.param_groups[0]["lr"] = max(2e-7, min(5e-5, lr * factor))
        self.w = check(self.net.export())
        return dict(
            kl=old_kl,
            anchor_kl=anchor,
            lr=lr,
            retries=retries,
            epochs=accepted,
            value_loss=torch.stack(losses).mean().item(),
            steps=len(s),
            reward=reward,
            n_full=int(b.lengths[: 12 if self.revised else 6].sum()),
            n_short=int(b.lengths[12 if self.revised else 6 :].sum()),
            early=sum(r["end"] not in ("running", "time") for r in b.rows),
            complete=sum(r["end"] == "time" for r in b.rows),
        )

    def save(self, path, step):
        np.savez(
            path / f"ppo-{step:04}.npz",
            weights=self.w,
            hz=200,
            ema=True,
            step=step,
            beta=self.beta,
            sigma=self.sigma,
        )
        torch.save(
            dict(
                step=step,
                beta=self.beta,
                actor=self.net.state_dict(),
                critic=self.value.state_dict(),
                opt=self.opt.state_dict(),
                vopt=self.vopt.state_dict(),
                gen=self.gen.get_state(),
                seed=self.seed,
                sigma=self.sigma,
            ),
            path / "last.pt",
        )


def save_failure(out, step, name, w, b, i, case, seed, sigma=SIGMA):
    n = b.rows[i]["decisions"]
    if b.trace.size:
        trace = b.trace[i]
    else:
        # Regenerate the original exploration stream for a batch without traces.
        eps = np.random.default_rng(seed)
        if i:
            eps.standard_normal((i, STEPS, 4), dtype="f")
        replay = roll([case], w, eps, sigma, jobs=1, record=True)
        if b.rows[i] != replay.rows[0] or not np.array_equal(b.data[i, :n], replay.data[0, :n]):
            raise RuntimeError("首个异常复现失败")
        trace = replay.trace[0]
    ms = round(1000 * b.rows[i]["duration_s"])
    np.savez_compressed(
        out / name / f"failure-{step:04}-{case['spec']['seed']}.npz",
        weights=w,
        hz=200,
        ema=True,
        seed=seed,
        index=i,
        case=json.dumps(case),
        start_ms=max(0, ms - 1500),
        trace=trace[max(0, ms - 1500) : ms],
        data=b.data[i, max(0, n - 300) : n],
    )


def run(out, updates, *, revised=False):
    setup()
    out.mkdir(parents=True)
    if revised:
        from pool_b import course as pool_b, SIGMA as sigma, SEED as seed

        batches_plan = pool_b("btrain", updates)
        groups = {"weak": 0.10, "medium": 0.75}
    else:
        sigma, seed = SIGMA, SEED
        batches_plan = course()[:updates]
        groups = dict(zip(("free", "anchor"), BETA, strict=True))
    agents = {
        name: Agent(baseline(), beta, revised=revised, sigma=sigma, seed=seed)
        for name, beta in groups.items()
    }
    for name in agents:
        (out / name).mkdir()
    with (
        ThreadPoolExecutor(2) as pool,
        (out / "updates.jsonl").open("x") as log,
        (out / "cases.jsonl").open("x") as records,
    ):
        for step, (cases, ends) in enumerate(batches_plan, 1):
            start = time.monotonic()
            noise_seed = seed + step

            def sample_one(agent, cases=cases, noise_seed=noise_seed, ends=ends):
                return roll(
                    cases,
                    agent.w,
                    np.random.default_rng(noise_seed),
                    sigma,
                    ends=ends,
                    jobs=12,
                    record=revised,
                )

            batches = list(pool.map(sample_one, agents.values()))
            elapsed = time.monotonic() - start
            if step == 1 and not np.array_equal(batches[0].data, batches[1].data):
                raise RuntimeError("两组初始轨迹不同")
            results = []
            for (name, agent), b in zip(agents.items(), batches, strict=True):
                for i, (case, limit, r) in enumerate(zip(cases, ends, b.rows, strict=True)):
                    if r["end"] not in ("time", "running"):
                        save_failure(out, step, name, agent.w, b, i, case, noise_seed, sigma)
                    print(
                        json.dumps(
                            dict(
                                step=step,
                                model=name,
                                **case,
                                limit=limit,
                                noise_seed=noise_seed,
                                **{
                                    k: r[k]
                                    for k in (
                                        "decisions",
                                        "end",
                                        "cut",
                                        "ball_peak_mm",
                                        "ball_rms_mm",
                                        "duration_s",
                                        "speed_mae",
                                        "pass",
                                    )
                                },
                            ),
                            allow_nan=False,
                        ),
                        file=records,
                    )
                tick = time.monotonic()
                row = agent.update(b)
                results.append(
                    dict(
                        step=step,
                        model=name,
                        **row,
                        both_sample_s=elapsed,
                        gpu_update_s=time.monotonic() - tick,
                    )
                )
                if step % (100 if revised else 20) == 0 or step == updates:
                    agent.save(out / name, step)
            for row in results:
                print(json.dumps(row, allow_nan=False), file=log, flush=True)
            records.flush()
            if revised and step % 100 == 0:
                (out / f"ready-{step}").touch()
            del batches, b
    print(updates, "paired updates", torch.cuda.max_memory_allocated() / 2**20, "MiB")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--updates", type=int, default=UPDATES)
    ap.add_argument("--e4b", action="store_true")
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.updates <= (400 if args.e4b else UPDATES):
        ap.error("请在 run/ 下建新目录，E4 最多 100 次，E4-B 最多 400 次")
    run(args.out, args.updates, revised=args.e4b)
