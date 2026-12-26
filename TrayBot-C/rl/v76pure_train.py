"""分层纯 PPO。1a、1b 或联合课程练底盘，2a 冻结底盘练托盘。"""

import argparse
import csv
import gzip
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from cuda_batch import CudaBackward
from torch import nn
from v7 import gae, init, logprob, mlp
import v76joint_course as joint_course
import v76tray_joint as mixed
from v76 import Actor, RoadTransition, clipped
from v76pure_audit import summarize, table
from v76pure_course import plan
from v76pure_eval import run as evaluate
from v76pure_ppo import RejectedStep, guarded_step, policy_mean
from v76pure_reward import score
from v76pure_sample import (
    CHASSIS, EMPTY, FIELDS, ROAD, STATE, Sampler, exploration_scale, exploration_std, inputs, metrics,
    TRAY_PARK_FLOOR, TRAY_PARK_SCALE,
)

GROUPS = ("all", "parked", "driving", "scaled", "restart")
TOTAL = 6500
ROAD_TOTAL = 3250
TRAY_TOTAL = 3200
RAMP = {"1a": 30, "1b": 15, "2a": 15, "joint": joint_course.RAMP, "2-joint": mixed.RAMP}
SEED = 1_660_000_000
BANK = 50
EPOCHS = 4
MINIS = 4
VALUE_SCALE = 100.0
RESIDUAL_COST = .10


class RoadActor(Actor):
    """Only the mirrored residual is trainable. The frozen prefix stays in native inference."""
    def __init__(self, path):
        super().__init__()
        self.base = np.load(path)
        if (self.base.shape != (CHASSIS,) or self.base.dtype != np.float32
                or not np.isfinite(self.base).all()):
            raise ValueError("expected frozen raw chassis")
        self.base.setflags(write=False)
        self.net = nn.Sequential(nn.Linear(134, 128), nn.ELU(), nn.Linear(128, 64),
                                 nn.ELU(), nn.Linear(64, 2))
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)
        self.log_std = nn.Parameter(torch.tensor([.075, .09]).log())

    def export(self):
        branch = super().export()
        assert branch.shape == (ROAD,)
        return np.concatenate((self.base, branch))


def residual_terms(x, m):
    # ref_v and ref_w come from the beginning of this decision, before sampling.
    gain = -np.expm1(-25 * (m["ref_v"]**2 + m["ref_w"]**2))
    correction = .5 * gain[..., None] * x["action"][..., :2]
    return gain > 0, RESIDUAL_COST * np.square(correction).sum(-1)


def schedule(stage, batch):
    bank = (batch - 1) // BANK
    return bank, min(1.0, bank / RAMP[stage]), batch % BANK == 0


def road_init(head, path):
    weights = np.load(path)
    if weights.shape != head.model.export().shape or weights.dtype != np.float32 or not np.isfinite(weights).all():
        raise ValueError("expected raw, finite chassis network")
    nn.utils.vector_to_parameters(tensor(weights), head.model.net.parameters())
    np.testing.assert_array_equal(head.model.export(), weights)
    return weights


def value_groups(specs, m, v, ret):
    """Store sufficient statistics for grouped, pre-update GAE target errors."""
    rows = []
    groups = np.array([s["group"] for s in specs])
    for name in sorted(set(groups)):
        idx = groups == name
        err = (v[idx] - ret[idx]).astype(float)
        target = ret[idx].astype(float)
        fail = m["end"][idx] > 1
        rows.append(dict(group=name, n=err.size, err=err.sum(), err2=(err**2).sum(),
                         target=target.sum(), target2=(target**2).sum(),
                         failures=fail.sum(), terminal_error=err[fail].sum()))
    return rows


def tensor(x):
    return torch.as_tensor(np.ascontiguousarray(x), device="cuda")


def masks(specs, scale, m, *, free=False):
    shape = m["v"].shape
    return [tensor(a).flatten() for a in (
        np.ones(shape, bool), m["parked"] > 0.5,
        (m["raw_v"] != 0) | (m["raw_w"] != 0),
        np.broadcast_to(scale[..., 2 if free else 0] < 1, shape),
        np.broadcast_to([[s["task"] == "restart"] for s in specs], shape),
    )]


class Update:
    """One CUDA graph and optimizer per network, with independent gradient clipping."""

    def __init__(self, model, lr):
        self.model = model.cuda()
        self.params = list(self.model.parameters())
        self.opt = torch.optim.Adam(self.params, lr=lr, eps=1e-5, fused=True)
        self.graphs = {}

    def backward(self, *args):
        self.opt.zero_grad(set_to_none=True)
        loss = self.loss(*args)
        loss.backward()
        norm = nn.utils.clip_grad_norm_(self.params, 1.0)
        return torch.stack((loss.detach(), norm))

    def grad(self, *args):
        size = len(args[0])
        if size not in self.graphs:
            self.graphs[size] = CudaBackward(self.backward, self.params, args)
        return self.graphs[size].replay(args).clone()


class Value(Update):
    def __init__(self):
        super().__init__(mlp([STATE, 512, 256, 128, 1]), 0.001)

    def loss(self, state, target):
        return nn.functional.smooth_l1_loss(self.model(state).flatten(), target)


class Head(Update):
    def __init__(self, wheels, lr, frozen=None, *, tray_park_floor=None):
        if frozen is not None:
            assert wheels
            actor = RoadActor(frozen)
        else:
            actor = Actor(tray=not wheels)
            nn.init.orthogonal_(actor.net[-1].weight, 0.01)
            nn.init.zeros_(actor.net[-1].bias)
        super().__init__(actor, lr)
        self.wheels = wheels
        self.tray_park_floor = tray_park_floor
        self.name = "chassis" if wheels else "tray"
        self.cols = slice(0, 2) if wheels else slice(2, 4)

    def loss(self, obs, action, old, factor, advantage):
        std = exploration_std(self.model, factor, wheels=self.wheels, tray_park_floor=self.tray_park_floor)
        return clipped(logprob(policy_mean(self.model, obs), action, std), old, advantage)[0]

    @torch.no_grad()
    def prepare(self, x, scale, sigma):
        # Always keep the actual conditioning observation (including sampled
        # wheel feed) and the effective behavior std, not the new one.
        c = self.cols
        obs = tensor(x[self.name]).flatten(0, 1)
        mu = tensor(x["mean"][..., c]).flatten(0, 1)
        action = tensor(x["action"][..., c]).flatten(0, 1)
        shape = x["action"][..., c].shape
        std = tensor(np.broadcast_to(sigma[..., c], shape)).reshape(-1, 2)
        factor = tensor(np.broadcast_to(scale[..., c], shape)).reshape(-1, 2)
        def check_ratio():
            old = logprob(mu, action, std)
            new_std = exploration_std(self.model, factor, wheels=self.wheels,
                                      tray_park_floor=self.tray_park_floor)
            start = logprob(policy_mean(self.model, obs), action, new_std)
            return old, (start - old).expm1().abs().max().item()

        old, fp32_error = check_ratio()
        ratio_error = fp32_error
        if np.isfinite(fp32_error) and fp32_error > 2e-4:
            # Small sigma magnifies native vs GPU accumulation error. Keep
            # the sampled distribution and the original bound unchanged.
            obs, action, mu, std, factor = (t.double() for t in (obs, action, mu, std, factor))
            old, ratio_error = check_ratio()
        if not np.isfinite(ratio_error) or ratio_error > 2e-4:
            raise FloatingPointError(f"{self.name}: ratio error {ratio_error}")
        self.data = (obs, action, old, factor)
        self.behavior = (obs, action, mu, std, factor)
        self.stats = dict(steps=0, halves=0, rejected=0, ratio_error=ratio_error, fp32_error=fp32_error,
                          lr=self.opt.param_groups[0]["lr"])
        self.proposals = []
        self.last = torch.zeros(len(GROUPS), device=obs.device)
        self.logs = []
        self.stopped = False

    def step(self, idx, adv, groups):
        if self.stopped:
            return
        # An exceptional batch must not replay the usual FP32 CUDA graph.
        backward = self.backward if self.data[0].dtype == torch.float64 else self.grad
        g = backward(*(a[idx] for a in self.data), adv[idx])
        self.logs.append(g)
        if not torch.isfinite(g).all().item():
            raise FloatingPointError(f"{self.name}: nonfinite loss or gradient norm")
        report = {}
        try:
            _, _, halves = guarded_step(
                self.model, self.opt, *self.behavior, groups, wheels=self.wheels,
                tray_park_floor=self.tray_park_floor, report=report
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

    def finish(self, counts):
        self.stats["loss"], self.stats["grad"] = torch.stack(self.logs).mean(0).tolist()
        proposals = torch.stack(self.proposals).amax(0).tolist()
        for name, count, proposed, accepted in zip(GROUPS, counts, proposals, self.last.tolist(), strict=True):
            self.stats[name + "_proposed"] = proposed if count else ""
            self.stats[name + "_kl"] = accepted if count else ""
        return {self.name + "_" + k: v for k, v in self.stats.items()}


def optimize(heads, value, state, target, advantage, groups, context):
    logs = []
    for epoch in range(EPOCHS):
        for j, idx in enumerate(torch.randperm(len(state), device=state.device).chunk(MINIS)):
            context.update(epoch=epoch, minibatch=j)
            for h in heads:
                # The first proposal can already exhaust the KL budget. Give
                # every transition a gradient before allowing an early stop.
                if not h.stopped and (epoch > 0 or j == 0):
                    context["network"] = h.name
                    h.step(idx if epoch else slice(None), advantage, groups)
            context["network"] = "critic"
            g = value.grad(state[idx], target[idx])
            if not torch.isfinite(g).all().item():
                raise FloatingPointError("nonfinite critic loss or gradient norm")
            logs.append(g)
            value.opt.step()
    return torch.stack(logs).mean(0).tolist()


class Trainer:
    def __init__(self, heads):
        self.heads = heads
        self.value = Value()
        self.context = {}

    @torch.no_grad()
    def sigma(self, scale):
        result = np.zeros_like(scale)
        for h in self.heads:
            result[..., h.cols] = exploration_std(
                h.model, tensor(scale[..., h.cols]), wheels=h.wheels
            ).cpu().numpy()
        return result

    def update(self, specs, rows, scale, sigma, free=False, *, warmup=False, diagnostics=False):
        x, m = inputs(rows), metrics(rows)
        reward = score(rows, free)
        groups = masks(specs, scale, m, free=free)
        residual = isinstance(self.heads[0].model, RoadActor)
        if residual:
            assert len(self.heads) == 1 and not free
            active, cost = residual_terms(x, m)
            reward -= cost
            enabled = tensor(active).flatten()
            groups = [g & enabled for g in groups]
        counts = torch.stack(groups).sum(1).tolist()
        state = tensor(x["state"]).flatten(0, 1)
        following = tensor(x["following"]).flatten(0, 1)
        with torch.no_grad():
            v, nv = (self.value.model(torch.cat((state, following))).reshape(2, *reward.shape)
                     .cpu().numpy() * VALUE_SCALE)
        a, ret = gae(reward, m["end"], v, nv)
        if diagnostics:
            self.values = value_groups(specs, m, v, ret)
        if residual:
            # Preserve complete GAE paths and critic targets. Only enabled
            # samples have a policy gradient or contribute to the KL budget.
            if not counts[0]:
                raise ValueError("residual training batch contains no driving")
            valid = a[active]
            normalized = (valid - valid.mean()) / (valid.std() + 1e-6)
            masked = np.zeros_like(a)
            masked[active] = normalized * (a.size / valid.size)
            adv = tensor(masked).flatten()
        else:
            adv = tensor((a - a.mean()) / (a.std() + 1e-6)).flatten()
        target = tensor(ret / VALUE_SCALE).flatten()
        for h in self.heads:
            h.prepare(x, scale, sigma)
        loss, grad = optimize([] if warmup else self.heads, self.value, state, target, adv, groups, self.context)
        result = dict(reward=reward.mean(), value_loss=loss, value_grad=grad,
                      ev=1 - a.var() / max(ret.var(), 1e-6))
        if residual:
            result["residual_cost"] = cost.mean()
        for name, count in zip(GROUPS, counts, strict=True):
            result[name + "_n"] = count
        for h in self.heads:
            if warmup:
                assert not h.logs and not h.opt.state and not any(p.requires_grad for p in h.params)
                result.update({h.name + "_" + k: v for k, v in h.stats.items()})
                result.update({h.name+"_"+k: "" for k in ["loss", "grad"] +
                               [g + suffix for g in GROUPS for suffix in ("_proposed", "_kl")]})
            else:
                result.update(h.finish(counts))
        return result


def snapshot(path, head, ema):
    path.mkdir()
    for label, w in (("raw", head.model.export()), ("ema", ema)):
        if not np.isfinite(w).all():
            raise FloatingPointError("invalid checkpoint")
        np.save(path / f"{label}.npy", w)
        np.testing.assert_array_equal(w, np.load(path / f"{label}.npy"))


def audit_bank(out, bank, specs, chunks):
    # Keep bank truncations separate from the environment's own time limits.
    episodes = summarize(specs, np.concatenate(chunks, axis=1))
    assert sum(r["steps"] for r in episodes) == len(chunks) * 6144
    for row in episodes:
        row["bank"] = bank
    with gzip.open(out / f"episodes-{bank:03d}.tsv.gz", "wt") as f:
        writer = csv.DictWriter(f, episodes[0], delimiter="\t", lineterminator="\n")
        writer.writeheader()
        writer.writerows(episodes)


def road_lr(batch, revised):
    if revised:
        return float(np.interp(batch, [51, 150, ROAD_TOTAL], [1e-5, 2e-4/3, 2.5e-5/3]))
    return float(np.interp(batch, [51, ROAD_TOTAL], [2e-4/3, 2.5e-5/3]))


def train(out, smoke=False, road_from=None, revised=False, residual=False, joint=False, tray_from=None,
          tray_park=False, tray_joint=False):
    free = tray_from is not None
    if tray_joint and (not free or tray_park):
        raise ValueError("--tray-joint requires --tray-from and sets its own exploration")
    tray_park = tray_park or tray_joint
    park_scale, park_floor = ((mixed.SCALE, mixed.FLOOR) if tray_joint else
                              (TRAY_PARK_SCALE, TRAY_PARK_FLOOR))
    if tray_park and not free:
        raise ValueError("--tray-park requires --tray-from")
    if free and (joint or road_from is not None or revised or residual):
        raise ValueError("2a only trains the tray")
    if free:
        from v76tray import frozen_chassis, monitor_tray
        drive = frozen_chassis(tray_from)
    if joint and (road_from is not None or revised or residual):
        raise ValueError("joint training starts with a new network")
    if residual:
        revised = True
    if revised and road_from is None:
        raise ValueError("1b-R requires --road-from")
    out.mkdir()
    road = road_from is not None
    stage = "1b" if road else "1a"
    seed, stream, steps = (1650100000, 9, 51) if smoke else (SEED, 0, ROAD_TOTAL if road else TOTAL)
    if free:
        stage = "2-joint" if tray_joint else "2a"
        tray_total = mixed.TOTAL if tray_joint else TRAY_TOTAL
        steps = 51 if smoke else tray_total
        seed += 2_000_000
    if joint:
        stage = "joint"
        steps = 51 if smoke else joint_course.BANKS * BANK
    if road:
        seed += 1000000
    init(seed)
    rng = np.random.default_rng(seed)
    head = Head(not free, 1e-4 if free else 2e-4, road_from if residual else None,
                tray_park_floor=park_floor if tray_park else None)
    if road:
        initial = head.model.export() if residual else road_init(head, road_from)
        if revised and not residual:
            with torch.no_grad():
                head.model.log_std.copy_(tensor(np.array([.045, .065], dtype="f")).log())
        transition = RoadTransition(2e-4)
        initial_std = head.model.log_std.detach().clone()
    trainer = Trainer([head])
    ema = head.model.export().copy()
    np.save(out / "initial.npy", ema)
    config = dict(stage=stage, seed=seed, stream=stream, steps=steps, epochs=EPOCHS,
                  actor_minis=[1] + [MINIS] * (EPOCHS - 1), critic_minis=MINIS,
                  lanes=48, horizon=128, bank=BANK, full_at=1+BANK*RAMP[stage], gamma=0.99, lam=0.95,
                  ema=1/64, value_scale=VALUE_SCALE, gpu=torch.cuda.get_device_name())
    if free:
        config.update(frozen=str(tray_from), sha256=hashlib.sha256(tray_from.read_bytes()).hexdigest(),
                      lr=[1e-4, 1.25e-5], std=[.04, .04], floor=[.002, .002])
        if tray_park:
            config.update(tray_park_scale=park_scale, tray_park_floor=park_floor)
        if tray_joint:
            config.update(quota_5=mixed.QUOTA, std_cap=[mixed.cap(1), mixed.cap(mixed.TOTAL)],
                          scene_base=mixed.BASE+stream*100_000)
    if joint:
        config.update(quota=joint_course.QUOTA, std_cap_batches=[1500, 8000],
                      std_cap=[joint_course.limits(b) for b in (1500, 8000)],
                      park_floor=.010, lr=[2e-4, 2.5e-5])
    if road:
        config.update(source=str(road_from), warmup=transition.warmup, lr=[2e-4/3, 2.5e-5/3],
                      std=head.model.log_std.detach().exp().tolist())
    if revised:
        config.update(revised=True, lr_batches=[51, 150, ROAD_TOTAL],
                      lr=[road_lr(b, True) for b in (51, 150, ROAD_TOTAL)], park_floor=.010)
    if residual:
        config.update(residual=True, residual_cost=RESIDUAL_COST, park_floor=None,
                      network=[134, 128, 64, 2], frozen=CHASSIS, gate="shaped_reference")
    (out / "config.json").write_text(json.dumps(config, indent=2))
    started = time.monotonic()
    adaptive = joint or (revised and not residual)
    screens = []
    values = []
    previous = None
    with (out / "updates.tsv").open("x") as f, gzip.open(out / "course.jsonl.gz", "xt") as course:
        for batch in range(1, steps + 1):
            bank, level, end = schedule(stage, batch)
            if (batch - 1) % BANK == 0:
                specs = (mixed.plan(bank, stream) if tray_joint else
                         joint_course.plan(bank, stream) if joint else
                         plan(stage, bank, level, stream, revised=revised))
                print(json.dumps(dict(bank=bank, level=level, specs=specs)), file=course)
                scale = np.ones((48, 1, 4), "f") if revised or joint or free else exploration_scale(specs)
                pool = Sampler(specs)
                chunks = []
            warmup = road and not transition.prepare(batch-1, head.model, head.opt)
            if joint:
                head.opt.param_groups[0]["lr"] = float(np.interp(
                    batch, [1, joint_course.BANKS * BANK], config["lr"]))
                with torch.no_grad():
                    log_std = head.model.log_std
                    log_std.clamp_(max=log_std.new_tensor(joint_course.limits(batch)).log())
            elif free:
                head.opt.param_groups[0]["lr"] = float(np.interp(batch, [1, tray_total], config["lr"]))
                if tray_joint:
                    with torch.no_grad():
                        head.model.log_std.clamp_(max=float(np.log(mixed.cap(batch))))
            elif road and not warmup:
                head.opt.param_groups[0]["lr"] = road_lr(batch, revised)
            elif not road:
                head.opt.param_groups[0]["lr"] = float(np.interp(batch, [1, TOTAL], [2e-4, 2.5e-5]))
            start = time.monotonic()
            sigma = trainer.sigma(scale)
            noise = rng.standard_normal((48, 128, 4), dtype="f")
            if not adaptive and not tray_park:
                noise *= sigma
            trainer.context = dict(batch=batch, bank=bank, seed=seed)
            rows = None
            try:
                if tray_park:
                    tray_std = sigma[0, 0, 2:].copy()
                    rows, factors, sigma = pool.adaptive_tray(
                        drive, head.model.export(), noise, tray_std, bank_end=end,
                        scale=park_scale, floor=park_floor)
                elif free:
                    assert not sigma[..., :2].any()
                    rows = pool.collect(drive, head.model.export(), noise=noise, bank_end=end)
                    factors = scale
                elif adaptive:
                    rows, factors, sigma = pool.adaptive(head.model.export(), noise, sigma[0,0,:2],
                                                         bank_end=end)
                else:
                    rows = pool.collect(head.model.export(), EMPTY, noise=noise, bank_end=end)
                    factors = scale
                sampled = time.monotonic()
                if not np.isfinite(rows).all():
                    raise FloatingPointError("invalid samples")
                m = metrics(rows)
                if tray_joint:
                    x = inputs(rows)
                    np.testing.assert_array_equal(x["mean"][..., :2], x["action"][..., :2])
                    np.testing.assert_array_equal(x["tray"][..., 27:29], x["wheel"])
                if smoke:
                    if (batch - 1) % BANK == 0:
                        assert (m["episode"][:, 0] == 0).all() and (m["age"][:, 0] == 1).all()
                    else:
                        keep = previous[0] == 0
                        np.testing.assert_array_equal(previous[1][keep], inputs(rows)["state"][keep, 0])
                    previous = (m["end"][:, -1].copy(), inputs(rows)["following"][:, -1].copy())
                    if end:
                        assert (previous[0] > 0).all() and (previous[0] == 1).any()
                log = trainer.update(specs, rows, factors, sigma, free=free,
                                     warmup=warmup, diagnostics=road or joint or free)
                raw = head.model.export()
                if residual:
                    np.testing.assert_array_equal(raw[:CHASSIS], initial[:CHASSIS])
                if warmup:
                    np.testing.assert_array_equal(raw, initial)
                    assert torch.equal(initial_std, head.model.log_std)
                if road or joint or free:
                    values.extend(dict(batch=batch, **r) for r in trainer.values)
                if not np.isfinite(raw).all():
                    raise FloatingPointError("nonfinite actor")
            except Exception:
                (out / "error.json").write_text(json.dumps(dict(trainer.context, specs=specs)))
                np.savez_compressed(out / "error.npz", rows=rows if rows is not None else EMPTY,
                                    noise=noise, sigma=sigma, raw=head.model.export(), ema=ema,
                                    factors=factors if rows is not None else EMPTY)
                torch.save(dict(actor=head.model.state_dict(), critic=trainer.value.model.state_dict(),
                                actor_opt=head.opt.state_dict(), critic_opt=trainer.value.opt.state_dict()),
                           out / "error.pt")
                raise
            updated = time.monotonic()
            ema += (raw - ema) / 64
            chunk = rows[..., -len(FIELDS):].copy()
            if end:
                # The last 128 s hold is a true timeout; other runs can be cut short.
                cut = (m["end"][:, -1] == 1) & (
                    m["age"][:, -1] < np.array([s["seconds"] * 50 for s in specs]))
                metrics(chunk)["end"][cut, -1] = 0
            chunks.append(chunk)
            if (m["end"] > 1).any() and not (out / "first-failure.npz").exists():
                k, j = np.argwhere(m["end"].T > 1)[0]
                np.savez_compressed(out / "first-failure.npz", batch=batch, lane=j, row=rows[j, :k+1])
            row = dict(batch=batch, bank=bank, level=level, sample_s=sampled-start, update_s=updated-sampled,
                       elapsed=time.monotonic()-started, failures=int((m["end"] > 1).sum()),
                       age=m["age"].mean(), speed=m["ev"].mean(), yaw=m["ew"].mean(),
                       raw_v=m["raw_ev"].mean(), raw_w=m["raw_ew"].mean(), sat=m["sat"].mean(),
                       common=sigma[..., 0].max(), diff=sigma[..., 1].max(),
                       quiet_common=sigma[..., 0].min(), quiet_diff=sigma[..., 1].min(), **log)
            if free:
                if not tray_park:
                    tray_std = sigma[0, 0, 2:]
                row.update(pitch_std=tray_std[0], roll_std=tray_std[1],
                           rms_mm=1000 * np.sqrt(np.average(m["ball_rms"]**2, weights=m["dt"])),
                           peak_mm=1000 * m["ball_peak"].max())
                if tray_park:
                    scaled = factors[..., 2] < 1
                    assert not sigma[..., :2].any() and scaled.sum() == log["scaled_n"]
                    assert not (scaled & ((m["raw_v"] != 0) | (m["raw_w"] != 0) | (m["parked"] == 0))).any()
                    quiet = factors[..., 2] == np.float32(park_scale)
                    row.update(quiet_n=quiet.sum(), quiet_pitch=sigma[..., 2].min(),
                               quiet_roll=sigma[..., 3].min(),
                               quiet_slew_sum=m["tray_slew"][quiet].sum(),
                               quiet_over004=(m["tray_slew"][quiet] > .004).sum())
            if batch == 1:
                writer = csv.DictWriter(f, row, delimiter="\t", lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            if end or batch == steps:
                f.flush()
                audit_bank(out, bank, specs, chunks)
                if road or joint or free:
                    table(out / f"values-{bank:03d}.tsv", values)
                    values.clear()
            if (batch % 500 == 0 or batch == steps or
                    (tray_joint and batch in (51, 250)) or
                    ((revised or joint or free) and not tray_joint and batch in (100, 250))):
                path = out / f"batch-{batch:04d}"
                snapshot(path, head, ema)
                if free:
                    np.testing.assert_array_equal(drive, np.load(tray_from))
                    result = (mixed.monitor(drive, ema, batch) if tray_joint else
                              monitor_tray(path, drive, ema, batch, smoke))
                    screens.extend(result)
                    table(out / "screen.tsv", screens)
                    print(batch, screens[-1], flush=True)
                    continue
                for result in evaluate(path, path / "monitor"):
                    screens.append(dict(batch=batch, **result))
                table(out / "screen.tsv", screens)
                print(batch, screens[-2], flush=True)
    (out / "elapsed.txt").write_text(str(time.monotonic()-started))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--smoke", action="store_true", help="independent 51-batch integration check")
    cli.add_argument("--road-from", type=Path, help="1b from final 1a EMA")
    cli.add_argument("--revised", action="store_true", help="1b-R exploration and road curriculum")
    cli.add_argument("--residual", action="store_true", help="freeze 1a and train a post-tanh road policy")
    cli.add_argument("--joint", action="store_true", help="from scratch, flat and roads in every batch")
    cli.add_argument("--tray-from", type=Path, help="2a from a frozen joint chassis, fresh tray PPO")
    cli.add_argument("--tray-park", action="store_true", help="2a-R adaptive tray exploration in settled holds")
    cli.add_argument("--tray-joint", action="store_true", help="mixed terrain and flat training of the tray")
    args = cli.parse_args()
    train(args.out, args.smoke, args.road_from, args.revised, args.residual, args.joint,
          args.tray_from, args.tray_park, args.tray_joint)
