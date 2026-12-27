"""固定球配对训练。短训通过后只能从同一份第 1850 批现场继续，不接受外部权重。"""

import argparse
import csv
import hashlib
import json
import subprocess
import time
import traceback
from pathlib import Path

import numpy as np
import torch
import v8_course as course
import v8_sac as sac
import v8r
from v7 import init
from v8_bench import prediction
from v8_screen import check, severe
from v76joint_course import limits as ppo_cap
from v76pure_reward import score
from v76pure_sample import FIELDS, Sampler, inputs, metrics
from v76pure_train import Head, Trainer, audit_bank

WARM = 8
UPDATES = 48
SIZE = 1024
SHORT = 1850
SCREENS = course.CHECKS
STEPS = course.LANES * course.HORIZON
clock = time.monotonic


def settings(method, smoke, revised=False):
    cfg = dict(
        method=method,
        smoke=smoke,
        seed=course.SEED + 100_000 * smoke,
        lanes=course.LANES,
        horizon=course.HORIZON,
        quota=course.QUOTA,
        bank=course.BANK,
        full_at=1501,
        batches=51 if smoke else course.TOTAL,
        dt_ms=1,
        physics="ReuseForward",
        gamma=0.99,
        ema=sac.EMA,
        checks=[51] if smoke else SCREENS,
        gpu=torch.cuda.get_device_name(),
        torch=torch.__version__,
    )
    if method == "sac":
        cfg.update(
            regularizer="LayerNorm",
            hidden=[512, 256, 128],
            tau=sac.TAU,
            replay=2_000_000,
            sampling="uniform",
            warm=WARM,
            updates=UPDATES,
            size=SIZE,
            lr=sac.rates(1).tolist(),
            final_lr=sac.rates(course.TOTAL).tolist(),
            h_fraction=sac.HT_FRACTION,
            init_fraction=sac.SIGMA_FRACTION,
            alpha=0.02,
            bounds=[sac.QUIET, sac.COLD, sac.CRUISE],
        )
    else:
        cfg.update(lr=[2e-4, 2.5e-5], lam=0.95, epochs=4, minis=4, group_kl=0.005)
    if revised:
        if method != "sac":
            raise ValueError("V8-2R only supports SAC")
        cfg.update(
            revised=True,
            horizon_q=v8r.HORIZON,
            retrace_lambda=v8r.LAMBDA,
            huber=v8r.DELTA,
            q_scale=v8r.SCALE,
            temperature="quiet_drive_centered",
        )
    return cfg


class PPO:
    def __init__(self):
        self.head = Head(True, 2e-4)
        self.net = Trainer([self.head])
        self.raw = self.head.model.export()
        self.scale = np.ones((course.LANES, 1, 4), "f")

    def collect(self, pool, normal, batch, end):
        self.head.opt.param_groups[0]["lr"] = float(np.interp(batch, [1, course.TOTAL], [2e-4, 2.5e-5]))
        with torch.no_grad():
            s = self.head.model.log_std
            s.clamp_(max=s.new_tensor(ppo_cap(batch)).log())
        sigma = self.net.sigma(self.scale)
        rows, self.factors, self.sigma = pool.adaptive(self.raw, normal, sigma[0, 0, :2], bank_end=end)
        return rows

    def train(self, rows, batch, specs):
        self.net.context = dict(batch=batch)
        log = self.net.update(specs, rows, self.factors, self.sigma)
        t = clock()
        self.raw = self.head.model.export()
        return dict(copy_s=0.0, sync_s=clock() - t, **log)

    def state(self):
        return dict(
            actor=self.head.model.state_dict(),
            critic=self.net.value.model.state_dict(),
            opt=[self.head.opt.state_dict(), self.net.value.opt.state_dict()],
        )


class Uniform:
    def __init__(self, revised=False):
        self.algorithm = v8r if revised else sac
        self.net = self.algorithm.SAC(norm=True)
        self.replay = self.algorithm.Replay()
        self.weights = self.net.actor.native()
        self.raw = self.weights[0]

    def collect(self, pool, normal, batch, end):
        rows, self.extra = sac.sample(pool, self.weights, normal, sac.bounds(batch), end)
        self.sigma = self.extra[..., 2:4]
        return rows

    def train(self, rows, batch, specs):
        data = self.algorithm.pack(rows, self.extra, batch)
        if batch <= 51:
            np.testing.assert_array_equal(data[:, sac.R], score(rows).flatten())
        t = clock()
        self.replay.add(data)
        torch.cuda.synchronize()
        copied = clock() - t
        if batch > WARM:
            log = self.net.update(self.replay, batch, UPDATES, SIZE)
        else:
            log = dict.fromkeys(self.net.stat, "")
        t = clock()
        self.weights = self.net.actor.native()
        self.raw = self.weights[0]
        return dict(
            copy_s=copied,
            sync_s=clock() - t,
            replay=self.replay.count,
            q_steps=self.net.updates,
            actor_lr=float(sac.rates(batch)[0]),
            critic_lr=float(sac.rates(batch)[1]),
            **log,
        )

    def state(self):
        return self.net.checkpoint()

    def snapshot(self, path, ema, rng):
        r = self.replay
        torch.save(
            dict(
                state=self.state(),
                ema=torch.from_numpy(ema),
                cursor=r.cursor,
                count=r.count,
                pool=r.data,
                random=rng.bit_generator.state,
                cuda=torch.cuda.get_rng_state(),
                cpu=torch.get_rng_state(),
                batch=SHORT,
            ),
            path,
        )

    def restore(self, path, rng):
        ck = torch.load(path, map_location="cpu", weights_only=True)
        assert ck["batch"] == SHORT and ck["state"]["updates"] == (SHORT - WARM) * UPDATES
        m, s, r = self.net, ck["state"], self.replay
        for name in ("actor", "q", "target"):
            getattr(m, name).load_state_dict(s[name])
        with torch.no_grad():
            m.log_alpha.copy_(s["log_alpha"])
        m.lr.copy_(s["lr"])
        m.b.copy_(s["bounds"])
        m.updates = s["updates"]
        for i, (opt, st) in enumerate(zip(m.optim, s["optim"], strict=True)):
            opt.load_state_dict(st)
            opt.param_groups[0]["lr"] = m.lr[i]
        r.data.copy_(ck["pool"])
        r.cursor, r.count = ck["cursor"], ck["count"]
        assert r.cursor == SHORT * STEPS % len(r.data) and r.count == len(r.data)
        assert torch.equal(ck["pool"], r.data.cpu())
        rng.bit_generator.state = ck["random"]
        torch.cuda.set_rng_state(ck["cuda"])
        torch.set_rng_state(ck["cpu"])
        self.weights = m.actor.native()
        self.raw = self.weights[0]
        return ck["ema"].numpy().copy()


def write_json(path, x):
    path.write_text(json.dumps(x, indent=2, allow_nan=False, default=float) + "\n")


def append(fp, row):
    writer = csv.DictWriter(fp, fieldnames=list(row), delimiter="\t", lineterminator="\n")
    if fp.tell() == 0:
        writer.writeheader()
    writer.writerow(row)
    fp.flush()


def save_weights(path, w, ema):
    path.mkdir(exist_ok=True)
    for name, arr in [("raw", w), ("ema", ema)]:
        file = path / f"{name}.npy"
        np.save(file, arr)
        assert np.load(file).tobytes() == arr.tobytes()


def mark_chunk(rows, bank_end, specs):
    m = metrics(rows)
    chunk = rows[..., -len(FIELDS) :].copy()
    if bank_end:
        cut = (m["end"][:, -1] == 1) & (m["age"][:, -1] < np.array([s["seconds"] * 50 for s in specs]))
        metrics(chunk)["end"][cut, -1] = 0
    return chunk


@torch.no_grad()
def diagnose(model, batch, rows, specs, fp):
    # Keep auditing randomness independent from the replay sampling stream.
    generator = torch.Generator(device="cuda").manual_seed(3482 + batch)
    for group in course.QUOTA:
        k = [i for i, s in enumerate(specs) if s["group"] == group]
        shape = (len(k) * course.HORIZON, 2)
        eps = torch.randn(shape, device="cuda", generator=generator)
        v = prediction(model.net, rows[k], model.extra[k], eps)
        append(fp, dict(batch=batch, group=group, **v))


def run(out, method, smoke, resume, revised=False):
    start = clock()
    cfg = settings(method, smoke, revised)
    seed = cfg["seed"]
    init(seed)
    torch.cuda.reset_peak_memory_stats()
    rng = np.random.default_rng(seed)
    model = Uniform(revised) if method == "sac" else PPO()
    first, elapsed, eval_s = 1, 0.0, 0.0
    end_at = 51 if smoke else (SHORT if method == "sac" and not resume else course.TOTAL)
    if resume:
        done = json.loads((out / "stage-1850.json").read_text())
        assert done["approved_for_review"] and not (out / "error.txt").exists()
        assert json.loads((out / "config.json").read_text()) == json.loads(json.dumps(cfg))
        with (out / "updates.tsv").open() as f:
            assert len(list(csv.DictReader(f, delimiter="\t"))) == SHORT
        ema = model.restore(out / "resume.pt", rng)
        for name, value in (("raw", model.raw), ("ema", ema)):
            np.testing.assert_array_equal(value, np.load(out / "01850" / f"{name}.npy"))
        first, elapsed, eval_s = SHORT + 1, done["elapsed"], done["eval_s"]
    else:
        write_json(out / "config.json", cfg)
        ema = model.raw.copy()
        np.save(out / "initial.npy", ema)
    with (
        (out / "updates.tsv").open("a") as events,
        (out / "predictions.tsv").open("a") as qs,
        (out / "course.jsonl").open("a") as scenarios,
        (out / "time.tsv").open("a") as times,
    ):
        specs, rows, normal = None, None, None
        last_end = prev = None
        saturation = 0
        for batch in range(first, end_at + 1):
            bank, level, end = course.schedule(batch)
            rows = None
            try:
                if (batch - 1) % course.BANK == 0:
                    specs = course.plan(bank, smoke=smoke)
                    print(
                        json.dumps(dict(bank=bank, level=level, specs=specs), separators=(",", ":")),
                        file=scenarios,
                        flush=True,
                    )
                    pool = Sampler(specs)
                    chunks = []
                normal = rng.standard_normal((course.LANES, course.HORIZON, 4), dtype="f")
                t = clock()
                rows = model.collect(pool, normal, batch, end)
                sampled = clock()
                if not np.isfinite(rows).all():
                    raise FloatingPointError("nonfinite physics/actor rollout")
                m = metrics(rows)
                if smoke:
                    if (batch - 1) % course.BANK == 0:
                        assert (m["episode"][:, 0] == 0).all() and (m["age"][:, 0] == 1).all()
                    else:
                        live = last_end == 0
                        np.testing.assert_array_equal(prev[live], inputs(rows)["state"][live, 0])
                    last_end = m["end"][:, -1].copy()
                    prev = inputs(rows)["following"][:, -1].copy()
                    if end:
                        assert (last_end > 0).all()
                if method == "sac" and (end or (smoke and batch == 51)):
                    # n-step errors must use the exact behavior actor, before this batch's update.
                    model.net.b.copy_(torch.from_numpy(sac.bounds(batch)))
                    diagnose(model, batch, rows, specs, qs)
                t2 = clock()
                log = model.train(rows, batch, specs)
                updated = clock()
                if (
                    not all(np.isfinite(float(v)) for v in log.values() if v != "")
                    or not np.isfinite(model.raw).all()
                ):
                    raise FloatingPointError("nonfinite update")
                ema += (model.raw - ema) * sac.EMA
                chunks.append(mark_chunk(rows, end, specs))
                failures = int((m["end"] > 1).sum())
                if failures and not (out / "first-failure.npz").exists():
                    j, i = np.argwhere(m["end"].T > 1)[0]
                    np.savez_compressed(
                        out / "first-failure.npz", lane=i, batch=batch, row=rows[i, : j + 1]
                    )
                record = dict(
                    batch=batch,
                    bank=bank,
                    level=level,
                    sample_s=sampled - t,
                    learn_s=updated - t2 - log["sync_s"] - log["copy_s"],
                    elapsed=elapsed + clock() - start,
                    failures=failures,
                    steps=batch * STEPS,
                    mean_age=m["age"].mean(),
                    speed=m["ev"].mean(),
                    yaw=m["ew"].mean(),
                    fast=int((abs(m["v"]) > 2.5).sum()),
                    parked=m["parked"].mean(),
                    sat=m["sat"].mean(),
                    return_step=score(rows).mean(),
                    sigma_min_c=model.sigma[..., 0].min(),
                    sigma_min_d=model.sigma[..., 1].min(),
                    sigma_max_c=model.sigma[..., 0].max(),
                    sigma_max_d=model.sigma[..., 1].max(),
                    **log,
                )
                append(events, record)
                if method == "sac" and batch > WARM and log["q_abs_max"] > 1000.0:
                    raise FloatingPointError("Q exceeded divergence boundary")
                saturation = saturation + 1 if record["sat"] > 0.80 else 0
                if saturation >= 10:
                    raise FloatingPointError("sustained saturation")
                if end:
                    audit_bank(out, bank, specs, chunks)
                if end or batch == end_at:
                    path = out / f"{batch:05d}"
                    save_weights(path, model.raw, ema)
                    if batch in cfg["checks"]:
                        t3 = clock()
                        info = check(
                            path,
                            ema,
                            batch,
                            quick=smoke,
                            critic=model.net.q if method == "sac" else None,
                        )
                        eval_s += clock() - t3
                        print(json.dumps(info, default=float), flush=True)
                        if not smoke:
                            problem = severe(info)
                            if problem:
                                raise FloatingPointError(problem)
                    if method == "sac" and batch in (1550, 1850):
                        replay = model.replay
                        full = float((replay.data[: replay.count, sac.TAG] >= 1501).float().mean())
                        write_json(
                            path / "fifo.json",
                            dict(full_fraction=full, count=replay.count, cursor=replay.cursor),
                        )
                        if batch == 1850:
                            assert full == 1.0
                    if batch == end_at:
                        save_weights(out, model.raw, ema)
                        torch.save(model.state(), out / "optimizer.pt")
                        if method == "sac" and batch == SHORT:
                            model.snapshot(out / "resume.pt", ema, rng)
                    now = elapsed + clock() - start
                    append(
                        times,
                        dict(
                            batch=batch,
                            steps=batch * STEPS,
                            elapsed=now,
                            eval_s=eval_s,
                            train_s=now - eval_s,
                            gpu_peak_mb=torch.cuda.max_memory_allocated() / 2**20,
                        ),
                    )
            except BaseException:
                (out / "error.txt").write_text(traceback.format_exc())
                write_json(out / "context.json", dict(batch=batch, bank=bank, level=level, specs=specs))
                np.savez_compressed(
                    out / "error.npz",
                    raw=model.raw,
                    ema=ema,
                    rows=rows if rows is not None else np.empty(0),
                    normal=normal,
                )
                torch.save(model.state(), out / "error.pt")
                raise
        write_json(
            out / f"stage-{end_at}.json",
            dict(
                batch=end_at,
                elapsed=now,
                eval_s=eval_s,
                steps=STEPS * end_at,
                approved_for_review=True,
                ema_sha256=hashlib.sha256((out / "ema.npy").read_bytes()).hexdigest(),
            ),
        )
        print("completed", method, end_at, round(now, 3), "seconds", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument("method", choices=("sac", "ppo"))
    ap.add_argument("--revised", action="store_true", help="使用 V8-2R 的 SAC 训练配方")
    which = ap.add_mutually_exclusive_group()
    which.add_argument("--smoke", action="store_true")
    which.add_argument("--continue-sac", action="store_true")
    a = ap.parse_args()
    if a.revised and a.method != "sac":
        ap.error("--revised requires sac")
    if a.continue_sac:
        if a.method != "sac" or not (a.out / "resume.pt").exists():
            ap.error("requires the actual SAC 1850-batch checkpoint")
    else:
        a.out.mkdir()
    with (a.out / "gpu.csv").open("a") as gpu:
        p = subprocess.Popen(
            [
                "nvidia-smi",
                "--query-gpu=utilization.gpu,memory.used,power.draw",
                "--format=csv,noheader,nounits",
                "-l",
                "1",
            ],
            stdout=gpu,
        )
        try:
            run(a.out, a.method, a.smoke, a.continue_sac, a.revised)
        finally:
            p.terminate()
            p.wait()


if __name__ == "__main__":
    main()
