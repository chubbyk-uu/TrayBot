"""在新生成的训练路况上采样和更新，不读取验收清单。"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch.utils.tensorboard import SummaryWriter

from batch import Batch, Policy, ROOT, native, scenarios
from ppo import PPO, export, reward


def train(args):
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    torch.use_deterministic_algorithms(True)
    rng = np.random.default_rng(args.seed)
    agent = PPO(args.device, mirror=args.mirror, feedback=args.feedback, speed_gain=args.speed_gain)
    mirror = args.mirror or args.feedback or bool(args.speed_gain)
    out = args.out.resolve()
    if ROOT / "run" not in out.parents or out.exists():
        raise ValueError("请在 run 下指定新的输出目录")
    out.mkdir(parents=True)
    meta = dict(vars(args), out=str(out), torch=torch.__version__,
                gpu=torch.cuda.get_device_name() if args.device == "cuda" else None)
    (out / "config.json").write_text(json.dumps(meta, indent=2))

    def current():
        return Policy(export(agent.actor), mirror, args.rate_weighted)

    def checkpoint(name):
        if mirror or args.rate_weighted:
            current().save(out / f"{name}.npz")
        else:
            np.save(out / f"{name}.npy", current().weights)

    checkpoint("initial")
    with SummaryWriter(str(out / "events")) as writer, (out / "updates.jsonl").open("x") as log:
        for i in range(args.updates):
            start = time.monotonic()
            difficulty = min(1., .25 + i * 2 / args.updates)
            cases = scenarios("train", args.seed, args.episodes, start=i * args.episodes, difficulty=difficulty)
            prefix = out / f"batch-{i:04d}"
            prefix.with_suffix(".json").write_text(json.dumps(cases, indent=2))
            sigma = .12
            noise = rng.standard_normal((len(cases), native.samples, 4), dtype=np.float32) * sigma
            batch = Batch(cases, current(), jobs=args.jobs, noise=noise)
            sample_s = time.monotonic() - start
            prefix.with_suffix(".metrics").write_text(json.dumps(batch.metrics, allow_nan=False))
            batch.validate()
            reference = None
            if args.paired:
                base = Batch(cases, jobs=args.jobs)
                prefix.with_suffix(".reference").write_text(json.dumps(base.metrics, allow_nan=False))
                base.validate()
                reference = reward(base)
                del base
            stats = agent.update(batch, sigma, reference)
            stats.update(update=i + 1, difficulty=difficulty, sample_s=sample_s, sim_s=batch.duration,
                         elapsed_s=time.monotonic() - start, sigma=sigma)
            for k, v in stats.items():
                writer.add_scalar("train/" + k, v, i + 1)
            print(json.dumps(stats, allow_nan=False), file=log, flush=True)
            checkpoint(f"actor-{i+1:04d}")
    print(json.dumps(stats), flush=True)


if __name__ == "__main__":
    import os
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=20261221)
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--episodes", type=int, default=12)
    parser.add_argument("--updates", type=int, default=24)
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cuda")
    parser.add_argument("--paired", action="store_true", help="减去同工况原生 V2.1 的折扣回报")
    parser.add_argument("--mirror", action="store_true", help="左右镜像对称的策略")
    parser.add_argument("--feedback", action="store_true", help="从滚动速度补偿开始，保留镜像对称")
    parser.add_argument("--speed-gain", type=float, default=0., help="纵向跟踪误差的初始反馈系数")
    parser.add_argument("--rate-weighted", action="store_true", help="按实测车身角速度平滑衰减轮端残差")
    args = parser.parse_args()
    if not np.isfinite(args.speed_gain):
        parser.error("invalid speed gain")
    if not 1 <= args.episodes <= 128 or not 1 <= args.jobs <= 128 or not 1 <= args.updates <= 300000 // args.episodes:
        parser.error("invalid episode count, worker count or update count")
    train(args)
