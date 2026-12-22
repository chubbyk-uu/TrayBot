"""E2 纯行为克隆训练。只读独立示范，梯度不经过教师或仿真。"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from bc_data import VERSION, case, check_split, fields, masks, new_run_target
from cuda_batch import CudaBackward
from student import CAPS, CHANNELS, FRAMES, HISTORY, INPUTS, Student, native, sample

TORQUE = [frame*CHANNELS+k for frame in range(FRAMES) for k in range(26, 30)]
WHEEL_EMA = [HISTORY+6+k for k in (3, 4, 10, 11)]
MODES = ("full", "ema", "none", "drop")


def masked_columns(mode):
    if mode not in MODES:
        raise ValueError("未知力矩历史设置")
    if mode == "none":
        return TORQUE + WHEEL_EMA
    return TORQUE if mode == "ema" else []


def group_mask(batch, keep):
    # One Bernoulli draw per decision, shared by all axes and all history frames.
    # No inverted dropout scaling. Surviving values retain their physical units.
    frames = batch[:, :HISTORY].view(-1, FRAMES, CHANNELS)
    frames[:, :, 26:30].mul_(keep[:, None, None])


def chunks(folder, hz, split):
    src = folder/f"{split}-{hz}"
    meta = json.loads((src/"manifest.json").read_text())
    if meta["hz"] != hz or meta["version"] != VERSION:
        raise ValueError("错误的示范版本或频率")
    for i in range(0, len(meta["rows"]), meta["jobs"]):
        x = np.load(src/f"x-{i}.npy", mmap_mode="r")
        a = np.load(src/f"audit-{i}.npy", mmap_mode="r")
        for r, obs, audit in zip(meta["rows"][i:i+meta["jobs"]], x, a, strict=True):
            n = r["labels"]["decisions"]
            yield r, obs[:n], fields(audit[:n], meta["schema"])


def data(args, split):
    sections, specs = [], []
    for r, x, f in chunks(args.data, args.hz, split):
        entry = dict(id=r["id"], spec=r["spec"])
        if entry != case(split, len(specs)):
            raise ValueError("示范分组或顺序与生成器不一致")
        specs.append(entry)
        clean, recovery, _ = masks(f)
        # Compare every model on the same reliable validation set including recovery.
        take = clean | (recovery & (args.recovery or split == "valid"))
        y = np.array(f["limited"][take]/CAPS, dtype="f")
        # Integrate the unfiltered episode first, including gaps in teacher labels.
        obs = x
        if args.heading or args.accumulate or args.bounded:
            obs = np.column_stack((x, native.student_heading(x, args.hz, args.accumulate, args.bounded)))
        sections.append(np.column_stack([obs[take], y]))
    ds = torch.from_numpy(np.concatenate(sections)).cuda()
    if args.short:
        ds[:, HISTORY+6:INPUTS] = 0
    blocked = masked_columns(args.torque)
    if blocked:
        ds[:, blocked] = 0
    return specs, ds


def drive(cases, weights, args):
    rows, _, _ = sample([c["spec"] for c in cases], weights, args.hz, jobs=args.jobs, ema=not args.short)
    return dict(passed=sum(r["pass"] for r in rows), ends=dict(Counter(r["end"] for r in rows)),
                durations=[round(r["duration_s"], 4) for r in rows])


def fit(args, aggregate=None, *, original_weights=None, perturb=None):
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    start = time.monotonic()
    train_cases, train = data(args, "train")
    valid_cases, valid = data(args, "valid")
    check_split(train_cases+valid_cases)
    # One schedule interval always contains the original number of demonstrations.
    # Adding student states must not silently increase the optimization budget.
    budget = len(train)
    scales = None
    if aggregate is not None:
        rows, weight = aggregate
        if (rows.shape[1:] != (train.shape[1],) or weight.shape != (len(rows),) or not len(rows)
                or args.heading or args.short or args.torque != "full" or args.hz != 200
                or not args.recovery or not np.isfinite(weight).all() or (weight <= 0).any()):
            raise ValueError("纠错样本配置不符")
        train = torch.cat((train, torch.from_numpy(rows).to(train)))
        if original_weights is not None and (original_weights.shape != (budget,) or
                not np.isfinite(original_weights).all() or (original_weights <= 0).any()):
            raise ValueError("原示范权重无效")
        original = train.new_ones(budget) if original_weights is None else torch.from_numpy(original_weights).to(train)
        scales = torch.cat((original, torch.from_numpy(weight).to(train)))
    net = Student(heading=args.heading, accumulate=args.accumulate, bounded=args.bounded).cuda()
    blocked = masked_columns(args.torque)
    if blocked:
        # Zero inputs give zero gradients. Zero initial columns keep the deployed
        # policy independent of masked fields without changing the E1 ABI.
        with torch.no_grad():
            net.net[0].weight[:, blocked] = 0
    if args.torque == "drop":
        mask_rng = torch.Generator(device="cuda").manual_seed(args.seed+1000000)
    opt = torch.optim.Adam(net.parameters(), lr=args.lr, fused=True)

    axis = torch.tensor([1., 1., args.gimbal, args.gimbal], device="cuda")

    def backward(batch, scale=None, *draws):
        opt.zero_grad(set_to_none=True)
        if perturb is None:
            mu, penalty = net.mean(batch[:, :-4]), 0.
        else:
            mu, penalty = perturb.forward(net, batch[:, :-4], draws)
        loss = F.smooth_l1_loss(mu.tanh(), batch[:, -4:], beta=args.beta, reduction="none")
        if scale is not None:
            loss = loss*scale[:, None]
        loss = (loss*axis).mean() + 1e-4*mu.square().mean() + penalty
        loss.backward()
        return torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)

    batch = args.batch
    inputs = (train[:batch],) if scales is None else (train[:batch], scales[:batch])
    if perturb is not None:
        if scales is None or args.hz != 200:
            raise ValueError("抗振训练需要 200 Hz 纠错示范")
        inputs += perturb.draw(batch)
    graph = CudaBackward(backward, list(net.parameters()), inputs)
    sampled = torch.zeros((), device="cuda", dtype=torch.long)
    draws = hashlib.sha256()
    updates = 0
    params = dict(vars(args), train=len(train), valid=len(valid), gpu=torch.cuda.get_device_name(),
                  version=VERSION, torch=torch.__version__)
    if scales is not None:
        params.update(original=budget, extra_samples=len(train)-budget, samples_per_epoch=budget)
    (args.out/"config.json").write_text(json.dumps(params, default=str, indent=2)+"\n")
    torch.cuda.reset_peak_memory_stats()
    gpu_time = 0
    with (args.out/"curve.jsonl").open("x") as log:
        for epoch in range(1, args.epochs+1):
            lr = args.lr*(.02+.98*.5*(1+math.cos(math.pi*(epoch-1)/args.epochs)))
            opt.param_groups[0]["lr"] = lr
            tick = time.monotonic()
            order = torch.randperm(len(train), device="cuda")[:budget]
            if scales is not None:
                sampled += (order >= budget).sum()
                draws.update(order.cpu().numpy().data)
            if args.torque == "drop":
                keep = torch.rand(len(train), device="cuda", generator=mask_rng) >= .5
            for i, ids in enumerate(order.split(batch)):
                part = train.index_select(0, ids)
                if args.torque == "drop":
                    group_mask(part, keep[i*batch:i*batch+len(ids)])
                inputs = (part,) if scales is None else (part, scales.index_select(0, ids))
                if perturb is not None:
                    inputs += perturb.draw(len(ids))
                if len(ids) == batch:
                    graph.replay(inputs)
                else:
                    backward(*inputs)
                opt.step()
                updates += 1
            torch.cuda.synchronize()
            gpu_time += time.monotonic()-tick
            if epoch != 1 and epoch % args.every and epoch != args.epochs:
                continue
            with torch.no_grad():
                pred = torch.cat([net(x[:, :-4]) for x in valid.split(8192)])
                err = (pred-valid[:, -4:]).abs()
                valid_loss = F.smooth_l1_loss(pred, valid[:, -4:], beta=args.beta).item()
                mae = (err.mean(0).cpu().numpy()*CAPS).tolist()
            w = net.export()
            if blocked and net.net[0].weight[:, blocked].count_nonzero().item():
                raise RuntimeError("被遮蔽的力矩仍有非零权重")
            np.savez(args.out/f"bc-{epoch:04}.npz", weights=w, hz=args.hz, ema=not args.short, epoch=epoch)
            check = drive(valid_cases[:4], w, args)
            row = dict(epoch=epoch, lr=lr, loss=valid_loss, mae=mae, probe=check,
                       train_s=gpu_time, total_s=time.monotonic()-start,
                       gpu_peak_mib=torch.cuda.max_memory_allocated()/2**20)
            if scales is not None:
                row.update(updates=updates, extra_draws=sampled.item(), total_draws=epoch*budget,
                           order_sha256=draws.hexdigest())
            print(json.dumps(row, allow_nan=False), file=log, flush=True)
    print(args.out, epoch, round(valid_loss, 7), np.round(mae, 4), check, round(gpu_time, 2), flush=True)


def parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--hz", type=int, default=250, choices=(250, 200))
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--seed", type=int, default=1249001)
    ap.add_argument("--lr", type=float, default=.001)
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--every", type=int, default=10)
    ap.add_argument("--batch", type=int, default=2048)
    ap.add_argument("--beta", type=float, default=.05)
    ap.add_argument("--gimbal", type=float, choices=(1., 2.), default=1.)
    ap.add_argument("--short", action="store_true")
    heading = ap.add_mutually_exclusive_group()
    heading.add_argument("--heading", action="store_true")
    heading.add_argument("--accumulate", action="store_true")
    heading.add_argument("--bounded", action="store_true", help="累计偏航误差，内部状态限于 ±1 rad")
    ap.add_argument("--recovery", action="store_true")
    ap.add_argument("--torque", choices=MODES, default="full")
    return ap


if __name__ == "__main__":
    ap = parser()
    args = ap.parse_args()
    if not new_run_target(args.out) or min(args.lr, args.beta, args.epochs, args.every, args.batch) <= 0:
        ap.error("训练参数需为正，输出目录需为 run/ 下的新目录")
    args.out.mkdir(parents=True)
    fit(args)
