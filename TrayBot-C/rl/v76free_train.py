"""自由球道路纯 PPO。用 2a 末批 EMA 续训，纯驻车仍参与训练。"""
import argparse
import csv
import gzip
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from v7 import init
from v76 import RoadTransition
from v76free_course import course, BATCHES
from v76free_probe import BASE, SIGMA
from v76pure_sample import FIELDS, Sampler, inputs, metrics
from v76pure_train import Head, Trainer, audit_bank, road_init, snapshot, table
from v76tray import FROZEN, SHA, frozen_chassis

FLAT_SHA = "32901e2946c57351115cc2d3ca7539fc27a048921a7bdfd251099703346539ee"
TRAY_LR = 1e-4 / 6
ROAD_SHA = "41774304d87720316202a2bc1ce01cfc3a596923b22143b4bbaac15fa98f1e19"
ROAD = BASE.parent / "tray-road"
WHEEL_STD = (.024, .035)
ROAD_STD = (.011708344, .017549105)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_head(wheels, lr, path, std):
    h = Head(wheels, lr)
    road_init(h, path)
    with torch.no_grad():
        h.model.log_std.copy_(torch.tensor(std, device="cuda").log())
    return h


def lr_at(batch, total, peak):
    return float(np.interp(batch, [51, 100, total], [peak/3, peak, peak/8]))


def make_heads():
    path = BASE / "ema.npy"
    if digest(path) != FLAT_SHA:
        raise ValueError("2b requires original 2a EMA")
    tray = load_head(False, TRAY_LR, path, [s*.5 for s in SIGMA])
    return [tray]


def branch_heads(branch):
    if branch not in ("frozen", "joint") or digest(ROAD/"ema.npy") != ROAD_SHA:
        raise ValueError("paired branches require the original 2b EMA")
    # Same generator consumption for A/B, including the critic initialization.
    wheel = load_head(True, TRAY_LR/5, FROZEN, WHEEL_STD)
    tray = load_head(False, TRAY_LR, ROAD/"ema.npy", ROAD_STD)
    if branch == "frozen":
        tray.frozen_std = wheel.model.log_std.detach().maximum(wheel.model.floor).exp().cpu().numpy()
    return [wheel, tray] if branch=="joint" else [tray]


def train(out, smoke=False, branch=None):
    stage = "3" if branch else "2b"
    total = BATCHES[stage]
    steps = 51 if smoke else total
    seed, stream = (1653100000, 9) if smoke else (1663000000, 0)
    if branch:
        seed += 1_000_000
    init(seed)
    drive = frozen_chassis()
    heads = branch_heads(branch) if branch else make_heads()
    tray = heads[-1]
    trainer = Trainer(heads)
    ema = {h.name: h.model.export().copy() for h in heads}
    std = {h.name: h.model.log_std.detach().clone() for h in heads}
    rates = {h.name: h.opt.param_groups[0]["lr"] for h in heads}
    rng = np.random.default_rng(seed)
    out.mkdir()
    for name, w in ema.items():
        np.save(out / f"{name}-initial.npy", w)
    transition = RoadTransition(1e-4)
    cfg = dict(stage=stage, steps=steps, seed=seed, stream=stream, warmup=transition.warmup,
               chassis_sha=SHA, tray_sha=FLAT_SHA, lanes=48, horizon=128, bank=50, ema=1/64,
               lr=rates, std={k: v.exp().tolist() for k, v in std.items()},
               gpu=torch.cuda.get_device_name())
    if branch:
        cfg.update(branch=branch, tray_sha=ROAD_SHA, wheel_probe=WHEEL_STD)
    (out / "config.json").write_text(json.dumps(cfg, indent=2))
    start = time.monotonic()
    with (out/"updates.tsv").open("x") as log, gzip.open(out/"course.jsonl.gz", "wt") as manifest:
        for batch in range(1, steps+1):
            bank, index = divmod(batch-1, 50)
            if not index:
                level, specs = course(stage, bank, stream)
                print(json.dumps(dict(bank=bank, level=level, specs=specs)), file=manifest)
                scale = np.ones((48, 1, 4), "f")
                pool = Sampler(specs)
                chunks, values = [], []
            warm = batch <= transition.warmup
            for h in heads:
                active = transition.prepare(batch-1, h.model, h.opt)
                assert active != warm
                if active:
                    h.opt.param_groups[0]["lr"] = lr_at(batch, total, rates[h.name])
            t = time.monotonic()
            sigma = trainer.sigma(scale)
            # Match training-time wheel excitation at the split. Only B can
            # change its wheel distribution. Evaluation uses deterministic means.
            if branch == "frozen":
                sigma[..., :2] = tray.frozen_std
            if branch == "joint":
                drive = heads[0].model.export()
            noise = rng.standard_normal((48, 128, 4), dtype="f") * sigma
            if not branch:
                assert not np.any(noise[..., :2])
            end = index == 49
            trainer.context = dict(batch=batch, bank=bank, seed=seed)
            rows = None
            try:
                rows = pool.collect(drive, tray.model.export(), noise=noise, bank_end=end)
                sampled = time.monotonic()
                if not np.isfinite(rows).all():
                    raise FloatingPointError("invalid samples")
                m, x = metrics(rows), inputs(rows)
                np.testing.assert_array_equal(x["tray"][..., 27:29], x["wheel"])
                if not branch:
                    np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
                if branch and (batch == 1 or batch == 51):
                    (out/f"rollout-{batch}.sha256").write_text(hashlib.sha256(rows.tobytes()).hexdigest())
                if smoke:
                    if not index:
                        assert (m["age"][:, 0] == 1).all() and not m["episode"][:, 0].any()
                    else:
                        keep = previous[0] == 0
                        np.testing.assert_array_equal(previous[1][keep], x["state"][keep, 0])
                    previous = (m["end"][:, -1].copy(), x["following"][:, -1].copy())
                result = trainer.update(specs, rows, scale, sigma, free=True, warmup=warm, diagnostics=True)
                for h in heads:
                    w = h.model.export()
                    if not np.isfinite(w).all():
                        raise FloatingPointError("invalid actor")
                    if warm:
                        np.testing.assert_array_equal(w, ema[h.name])
                        assert torch.equal(std[h.name], h.model.log_std)
                    ema[h.name] += (w - ema[h.name])/64
                updated = time.monotonic()
            except Exception:
                (out/"error.json").write_text(json.dumps(dict(trainer.context, specs=specs)))
                np.savez_compressed(out/"error.npz", rows=rows if rows is not None else [],
                                    noise=noise, sigma=sigma, drive=drive, tray=tray.model.export())
                torch.save({h.name: (h.model.state_dict(), h.opt.state_dict()) for h in heads}, out/"error.pt")
                raise
            values.extend(dict(batch=batch, **v) for v in trainer.values)
            chunk = rows[..., -len(FIELDS):].copy()
            if end:
                assert (m["end"][:, -1] > 0).all()
                cut = (m["end"][:, -1] == 1) & (
                    m["age"][:, -1] < np.array([s["seconds"]*50 for s in specs]))
                metrics(chunk)["end"][cut, -1] = 0
            chunks.append(chunk)
            if (m["end"] > 1).any() and not (out/"first-failure.npz").exists():
                k, j = np.argwhere(m["end"].T > 1)[0]
                np.savez_compressed(out/"first-failure.npz", batch=batch, lane=j, row=rows[j,:k+1])
            row = dict(batch=batch, bank=bank, level=level, warmup=warm,
                       sample_s=sampled-t, update_s=updated-sampled, elapsed=updated-start,
                       failures=int((m["end"] > 1).sum()), speed=m["ev"].mean(), yaw=m["ew"].mean(),
                       raw_v=m["raw_ev"].mean(), raw_w=m["raw_ew"].mean(), sat=m["sat"].mean(),
                       rms_mm=1000*np.sqrt(np.average(m["ball_rms"]**2, weights=m["dt"])),
                       peak_mm=1000*m["ball_peak"].max(), common=sigma[..., 0].max(), diff=sigma[..., 1].max(),
                       pitch_std=sigma[..., 2].max(), roll_std=sigma[..., 3].max(), **result)
            if batch == 1:
                writer = csv.DictWriter(log, row, delimiter="\t", lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            if end or batch == steps:
                log.flush()
                audit_bank(out, bank, specs, chunks)
                table(out/f"values-{bank:03d}.tsv", values)
            if batch in (100, 250, steps) or batch % 500 == 0:
                path = out/f"batch-{batch:04d}"
                snapshot(path, tray, ema["tray"])
                if branch == "joint":
                    np.save(path/"chassis-ema.npy", ema["chassis"])
                    np.save(path/"chassis-raw.npy", heads[0].model.export())
                else:
                    np.testing.assert_array_equal(drive, frozen_chassis())
                print(batch, result["tray_steps"], result["tray_ratio_error"], updated-start, flush=True)
    (out/"elapsed.txt").write_text(str(time.monotonic()-start))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--smoke", action="store_true")
    p.add_argument("--branch", choices=("frozen","joint"))
    opt = p.parse_args()
    train(opt.out, opt.smoke, opt.branch)
