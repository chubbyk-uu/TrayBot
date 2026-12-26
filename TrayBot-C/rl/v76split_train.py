"""V7.6 Pure 2a-Split: 双分支纯 PPO 自由球托盘训练。

冻结联合课程底盘且轮端探索为零。在 2a 纯平地课程基础上补充少量长驻车，
将托盘拆分为按现有因果 parked 锁存标志精确路由的两个独立镜像 MLP：
- tray_drive: 仅从 parked == 0 样本更新，独立可学习 std (初值 0.04)
- tray_park : 仅从 parked == 1 样本更新，独立可学习 std (初值 0.02)
共享完整轨迹 GAE 与 Critic，末批 EMA 为唯一正式判定对象。
"""

import argparse
import csv
import gzip
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from v7 import gae, init, logprob
from v76 import Actor, clipped
from v76pure_audit import table
from v76pure_course import plan as base_plan
from v76pure_ppo import RejectedStep, guarded_step, policy_mean
from v76pure_reward import score
from v76pure_sample import CHASSIS, FIELDS, SPLIT_TRAY, TRAY, Sampler, inputs, metrics
from v76pure_train import (
    BANK,
    EPOCHS,
    MINIS,
    SEED,
    VALUE_SCALE,
    Value,
    audit_bank,
    tensor,
    value_groups,
)
from v76tray import frozen_chassis
from v76tray_joint import monitor as screen_monitor

TOTAL = 3600
RAMP = 15
DRIVE_STD = (0.04, 0.04)
PARK_STD = (0.02, 0.02)
LR = (1e-4, 1.25e-5)
FROZEN = Path("reference/rl-v76/pure/joint/ema.npy")


def split_plan(bank, level, stream=0):
    """复用 2a 纯平地课程，仅将每组 12 条驻车中的第 2 条 delayed/early 升格为 128 s / 64 s 静停。"""
    specs = base_plan("2a", bank, level, stream)
    seen = {"delayed": 0, "early": 0}
    for s in specs:
        if s["group"] != "park":
            continue
        t = s["task"]
        if t in seen:
            seen[t] += 1
            if seen[t] == 2:
                s.pop("push", None)
                s.pop("onset_ms", None)
                s["task"] = "hold"
                s["tilt"] = 0.0
                s["seconds"] = 128 if t == "delayed" else 64
    return specs


class SplitHead:
    """单个托盘分支，仅在自身活跃掩码上计算梯度、KL 和参数更新。"""

    def __init__(self, name, init_std, lr, group_names):
        self.name = name
        self.group_names = group_names
        actor = Actor(tray=True)
        nn.init.orthogonal_(actor.net[-1].weight, 0.01)
        nn.init.zeros_(actor.net[-1].bias)
        with torch.no_grad():
            actor.log_std.copy_(torch.tensor(init_std, dtype=torch.float32).log())
        self.model = actor.cuda()
        self.params = list(self.model.parameters())
        self.opt = torch.optim.Adam(self.params, lr=lr, eps=1e-5, fused=True)

    @torch.no_grad()
    def std_pair(self):
        s = self.model.log_std.clamp(max=0).maximum(self.model.floor).exp()
        return s.detach().cpu().numpy().astype(np.float32)

    def _loss(self, obs, action, old, adv):
        std = self.model.log_std.clamp(max=0).maximum(self.model.floor).exp()
        return clipped(logprob(policy_mean(self.model, obs), action, std), old, adv)[0]

    def _backward(self, obs, action, old, adv):
        self.opt.zero_grad(set_to_none=True)
        loss = self._loss(obs, action, old, adv)
        loss.backward()
        norm = nn.utils.clip_grad_norm_(self.params, 1.0)
        return torch.stack((loss.detach(), norm))

    @torch.no_grad()
    def prepare(self, obs, action, mu, sigma, adv, masks_active):
        self.n = len(obs)
        self.stats = dict(
            n=self.n,
            steps=0,
            halves=0,
            rejected=0,
            ratio_error=0.0,
            fp32_error=0.0,
            lr=self.opt.param_groups[0]["lr"],
        )
        self.stopped = self.n < MINIS
        self.logs = []
        self.proposals = []
        self.groups = masks_active
        self.counts = [int(g.sum().item()) for g in masks_active]
        self.last = torch.zeros(len(masks_active), device="cuda")
        if self.stopped:
            return
        ones = torch.ones_like(sigma)

        def check_ratio():
            old = logprob(mu, action, sigma)
            new_std = self.model.log_std.clamp(max=0).maximum(self.model.floor).exp()
            start = logprob(policy_mean(self.model, obs), action, new_std)
            return old, (start - old).expm1().abs().max().item()

        old, fp32_error = check_ratio()
        ratio_error = fp32_error
        if np.isfinite(fp32_error) and fp32_error > 2e-4:
            obs, action, mu, sigma, ones = (t.double() for t in (obs, action, mu, sigma, ones))
            old, ratio_error = check_ratio()
        if not np.isfinite(ratio_error) or ratio_error > 2e-4:
            raise FloatingPointError(f"{self.name}: ratio error {ratio_error}")
        self.stats["ratio_error"] = ratio_error
        self.stats["fp32_error"] = fp32_error
        self.data = (obs, action, old, adv)
        self.behavior = (obs, action, mu, sigma, ones)

    def step(self, idx):
        if self.stopped:
            return
        obs, action, old, adv = self.data
        g = self._backward(obs[idx], action[idx], old[idx], adv[idx])
        self.logs.append(g)
        if not torch.isfinite(g).all().item():
            raise FloatingPointError(f"{self.name}: nonfinite loss or gradient norm")
        report = {}
        try:
            _, _, halves = guarded_step(
                self.model,
                self.opt,
                *self.behavior,
                self.groups,
                wheels=False,
                tray_park_floor=None,
                report=report,
            )
        except RejectedStep:
            self.stats.update(halves=12, rejected=1)
            self.stopped = True
        else:
            self.last = report["accepted"]
            self.stats["steps"] += 1
            self.stats["halves"] = halves
            self.stopped = halves > 0
        self.proposals.append(report["proposed"])

    def finish(self):
        if self.logs:
            self.stats["loss"], self.stats["grad"] = torch.stack(self.logs).mean(0).tolist()
        else:
            self.stats["loss"], self.stats["grad"] = "", ""
        if self.proposals:
            proposals = torch.stack(self.proposals).amax(0).tolist()
        else:
            proposals = [0.0] * len(self.group_names)
        for gname, count, prop, acc in zip(
            self.group_names, self.counts, proposals, self.last.tolist(), strict=True
        ):
            self.stats[gname + "_n"] = count
            self.stats[gname + "_proposed"] = prop if count else ""
            self.stats[gname + "_kl"] = acc if count else ""
        return {self.name + "_" + k: v for k, v in self.stats.items()}


def export_split(drive_head, park_head):
    w = np.concatenate((drive_head.model.export(), park_head.model.export())).astype(np.float32)
    assert w.shape == (SPLIT_TRAY,)
    return w


def snapshot_split(path, drive_head, park_head, ema):
    path.mkdir()
    for label, w in (("raw", export_split(drive_head, park_head)), ("ema", ema)):
        if w.shape != (SPLIT_TRAY,) or not np.isfinite(w).all():
            raise FloatingPointError("invalid split checkpoint")
        np.save(path / f"{label}.npy", w)
        np.testing.assert_array_equal(w, np.load(path / f"{label}.npy"))


def update_split(drive_head, park_head, value, specs, rows, parked_mask, sigma):
    x, m = inputs(rows), metrics(rows)
    reward = score(rows, free=True)
    state = tensor(x["state"]).flatten(0, 1)
    following = tensor(x["following"]).flatten(0, 1)
    with torch.no_grad():
        v, nv = (
            value.model(torch.cat((state, following))).reshape(2, *reward.shape).cpu().numpy()
            * VALUE_SCALE
        )
    a, ret = gae(reward, m["end"], v, nv)
    vgroups = value_groups(specs, m, v, ret)
    target = tensor(ret / VALUE_SCALE).flatten()

    obs_all = tensor(x["tray"]).flatten(0, 1)
    mu_all = tensor(x["mean"][..., 2:4]).flatten(0, 1)
    act_all = tensor(x["action"][..., 2:4]).flatten(0, 1)
    std_all = tensor(sigma[..., 2:4]).flatten(0, 1)
    park_flat = tensor(parked_mask).flatten()
    np.testing.assert_array_equal(parked_mask, x["tray"][..., 199] > 0.5)

    # Strict mask isolation per branch, with per-branch advantage normalization.
    driving_cmd = tensor((m["raw_v"] != 0) | (m["raw_w"] != 0)).flatten()
    restart_lane = tensor(
        np.broadcast_to([[s["task"] == "restart"] for s in specs], m["v"].shape)
    ).flatten()
    pushed = tensor(m["push"] > 0.5).flatten()
    quiet_cmd = tensor((m["raw_v"] == 0) & (m["raw_w"] == 0) & (m["push"] < 0.5)).flatten()

    for head, active, submasks in (
        (drive_head, ~park_flat, [torch.ones_like(park_flat), driving_cmd, restart_lane]),
        (park_head, park_flat, [torch.ones_like(park_flat), quiet_cmd, pushed]),
    ):
        idx = active.nonzero(as_tuple=False).flatten()
        if len(idx) >= MINIS:
            a_sub = a.reshape(-1)[idx.cpu().numpy()]
            adv_sub = tensor((a_sub - a_sub.mean()) / (a_sub.std() + 1e-6))
            head.prepare(
                obs_all[idx],
                act_all[idx],
                mu_all[idx],
                std_all[idx],
                adv_sub,
                [sm[idx] for sm in submasks],
            )
        else:
            head.prepare(
                obs_all[:0],
                act_all[:0],
                mu_all[:0],
                std_all[:0],
                tensor(np.zeros(0, "f")),
                [sm[:0] for sm in submasks],
            )

    # Optimize Critic on full trajectories and each tray head strictly on its own active subset.
    critic_logs = []
    for epoch in range(EPOCHS):
        for j, idx in enumerate(torch.randperm(len(state), device=state.device).chunk(MINIS)):
            g = value.grad(state[idx], target[idx])
            if not torch.isfinite(g).all().item():
                raise FloatingPointError("nonfinite critic loss or gradient norm")
            critic_logs.append(g)
            value.opt.step()
        for head in (drive_head, park_head):
            if head.stopped:
                continue
            if epoch == 0:
                head.step(slice(None))
            else:
                for sub_idx in torch.randperm(head.n, device=state.device).chunk(MINIS):
                    if head.stopped:
                        break
                    head.step(sub_idx)

    loss, grad = torch.stack(critic_logs).mean(0).tolist()
    result = dict(
        reward=float(reward.mean()),
        value_loss=loss,
        value_grad=grad,
        ev=float(1 - a.var() / max(ret.var(), 1e-6)),
    )
    result.update(drive_head.finish())
    result.update(park_head.finish())
    return result, vgroups


def train(out, smoke=False, total=TOTAL, tray_from=FROZEN):
    out.mkdir()
    drive_w = frozen_chassis(tray_from)
    assert drive_w.shape == (CHASSIS,)
    seed, stream, steps = (1652100000, 9, 51) if smoke else (SEED + 2_000_000, 0, total)
    init(seed)
    rng = np.random.default_rng(seed)
    drive_head = SplitHead("drive", DRIVE_STD, LR[0], ("all", "driving", "restart"))
    park_head = SplitHead("park", PARK_STD, LR[0], ("all", "quiet", "pushed"))
    value = Value()
    ema = export_split(drive_head, park_head).copy()
    np.save(out / "initial.npy", ema)
    config = dict(
        stage="2a-split",
        seed=seed,
        stream=stream,
        steps=steps,
        epochs=EPOCHS,
        minis=MINIS,
        lanes=48,
        horizon=128,
        bank=BANK,
        full_at=1 + BANK * RAMP,
        gamma=0.99,
        lam=0.95,
        ema=1 / 64,
        value_scale=VALUE_SCALE,
        frozen=str(tray_from),
        sha256=hashlib.sha256(tray_from.read_bytes()).hexdigest(),
        lr=list(LR),
        drive_std=list(DRIVE_STD),
        park_std=list(PARK_STD),
        floor=[0.002, 0.002],
        gpu=torch.cuda.get_device_name(),
    )
    (out / "config.json").write_text(json.dumps(config, indent=2))
    started = time.monotonic()
    screens = []
    values = []
    previous = None
    with (out / "updates.tsv").open("x") as f, gzip.open(out / "course.jsonl.gz", "xt") as cfile:
        for batch in range(1, steps + 1):
            bank = (batch - 1) // BANK
            level = min(1.0, bank / RAMP)
            end = batch % BANK == 0
            if (batch - 1) % BANK == 0:
                specs = split_plan(bank, level, stream)
                print(json.dumps(dict(bank=bank, level=level, specs=specs)), file=cfile)
                pool = Sampler(specs)
                chunks = []
            lr = float(np.interp(batch, [1, steps], LR))
            for h in (drive_head, park_head):
                h.opt.param_groups[0]["lr"] = lr
            t0 = time.monotonic()
            d_std = drive_head.std_pair()
            p_std = park_head.std_pair()
            noise = rng.standard_normal((48, 128, 4), dtype="f")
            raw_before = export_split(drive_head, park_head)
            rows, parked_mask, sigma = pool.split_tray(
                drive_w, raw_before, noise, d_std.tolist(), p_std.tolist(), bank_end=end
            )
            t1 = time.monotonic()
            if not np.isfinite(rows).all():
                raise FloatingPointError("invalid samples")
            x, m = inputs(rows), metrics(rows)
            np.testing.assert_array_equal(x["mean"][..., :2], x["action"][..., :2])
            np.testing.assert_array_equal(x["tray"][..., 27:29], x["wheel"])
            if smoke:
                if (batch - 1) % BANK == 0:
                    assert (m["episode"][:, 0] == 0).all() and (m["age"][:, 0] == 1).all()
                else:
                    keep = previous[0] == 0
                    np.testing.assert_array_equal(previous[1][keep], x["state"][keep, 0])
                previous = (m["end"][:, -1].copy(), x["following"][:, -1].copy())
                if end:
                    assert (previous[0] > 0).all() and (previous[0] == 1).any()
            log, vgroups = update_split(drive_head, park_head, value, specs, rows, parked_mask, sigma)
            values.extend(dict(batch=batch, **r) for r in vgroups)
            raw = export_split(drive_head, park_head)
            if not np.isfinite(raw).all():
                raise FloatingPointError("nonfinite split actor")
            t2 = time.monotonic()
            ema += (raw - ema) / 64
            chunk = rows[..., -len(FIELDS):].copy()
            if end:
                cut = (m["end"][:, -1] == 1) & (
                    m["age"][:, -1] < np.array([s["seconds"] * 50 for s in specs])
                )
                metrics(chunk)["end"][cut, -1] = 0
            chunks.append(chunk)
            if (m["end"] > 1).any() and not (out / "first-failure.npz").exists():
                k, j = np.argwhere(m["end"].T > 1)[0]
                np.savez_compressed(out / "first-failure.npz", batch=batch, lane=j, row=rows[j, : k + 1])
            row = dict(
                batch=batch,
                bank=bank,
                level=level,
                sample_s=t1 - t0,
                update_s=t2 - t1,
                elapsed=time.monotonic() - started,
                failures=int((m["end"] > 1).sum()),
                age=float(m["age"].mean()),
                speed=float(m["ev"].mean()),
                yaw=float(m["ew"].mean()),
                drive_pitch_std=float(d_std[0]),
                drive_roll_std=float(d_std[1]),
                park_pitch_std=float(p_std[0]),
                park_roll_std=float(p_std[1]),
                rms_mm=float(1000 * np.sqrt(np.average(m["ball_rms"] ** 2, weights=m["dt"]))),
                peak_mm=float(1000 * m["ball_peak"].max()),
                parked_frac=float(parked_mask.mean()),
                **log,
            )
            if batch == 1:
                writer = csv.DictWriter(f, row, delimiter="\t", lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            if end or batch == steps:
                f.flush()
                audit_bank(out, bank, specs, chunks)
                table(out / f"values-{bank:03d}.tsv", values)
                values.clear()
            if batch in (51, 250) or batch % 500 == 0 or batch == steps:
                path = out / f"batch-{batch:04d}"
                snapshot_split(path, drive_head, park_head, ema)
                np.testing.assert_array_equal(drive_w, np.load(tray_from))
                result = screen_monitor(drive_w, ema, batch)
                screens.extend(result)
                table(out / "screen.tsv", screens)
                fast_ok = sum(r["passed"] for r in result if r["group"] == "M3")
                park_ok = sum(r["passed"] for r in result if r["group"] == "park")
                br = next(r for r in result if r["group"] == "brake")
                main = next(r for r in result if r["id"] == "park/830-fixed_mass")
                print(
                    f"batch={batch:4d} fast={fast_ok:2d}/10 br_pk={br['peak']:.1f} "
                    f"park={park_ok:2d}/18 p830={main['pitch'] or 0:.3f} r830={main['roll'] or 0:.3f} "
                    f"d_std={d_std[0]:.4f} p_std={p_std[0]:.4f}",
                    flush=True,
                )
    (out / "elapsed.txt").write_text(str(time.monotonic() - started))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("--smoke", action="store_true")
    cli.add_argument("--steps", type=int, default=TOTAL)
    cli.add_argument("--tray-from", type=Path, default=FROZEN)
    args = cli.parse_args()
    train(args.out, args.smoke, args.steps, args.tray_from)
