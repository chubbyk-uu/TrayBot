"""V3-C 固定难度训练。默认只跑小规模实验。"""
import argparse
import json
import os
from pathlib import Path
import time

import numpy as np
import torch
from torch.utils.tensorboard import SummaryWriter

from batch_c import PolicyC, Sample, ROOT, curriculum
from ppo_c import Agent, export


def train(args):
    out = args.out.resolve()
    if ROOT / "run" not in out.parents or out.exists():
        raise ValueError("请在 run 下指定新目录")
    if not (1 <= args.jobs <= 128 and 1 <= args.episodes <= 128 and
            1 <= args.updates <= 300000//args.episodes and 0 <= args.difficulty <= 1):
        raise ValueError("invalid training schedule")
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    torch.use_deterministic_algorithms(True)
    rng = np.random.default_rng(args.seed)
    agent = Agent(args.device)
    cap = .02 if args.trim else args.gimbal
    caps = (args.wheel, args.wheel, cap, cap)
    out.mkdir(parents=True)
    meta = dict(vars(args), out=str(out), caps=caps, torch=torch.__version__,
                gpu=torch.cuda.get_device_name() if args.device == "cuda" else None)
    (out/"config.json").write_text(json.dumps(meta, indent=2))

    def checkpoint():
        return PolicyC(export(agent.actor), args.hz, caps, args.trim)

    checkpoint().save(out/"initial.npz")
    with SummaryWriter(str(out/"events")) as writer, (out/"updates.jsonl").open("x") as log:
        for i in range(args.updates):
            start = time.monotonic()
            cases = curriculum(args.seed, i*args.episodes, args.episodes, args.difficulty)
            prefix = out/f"batch-{i:04d}"
            prefix.with_suffix(".json").write_text(json.dumps(cases, indent=2))
            noise = rng.standard_normal((len(cases), args.hz*7, 4), dtype=np.float32)*agent.sigma()
            batch = Sample(cases, checkpoint(), jobs=args.jobs, noise=noise, short=True)
            sample_s = time.monotonic()-start
            prefix.with_suffix(".metrics").write_text(json.dumps(batch.metrics, allow_nan=False))
            batch.validate()
            stats = agent.update(batch, caps)
            stats.update(update=i+1, sample_s=sample_s, sim_s=batch.duration, elapsed_s=time.monotonic()-start)
            for k, v in stats.items():
                if k == "sigma":
                    for j, std in enumerate(v):
                        writer.add_scalar(f"sigma/{j}", std, i+1)
                else:
                    writer.add_scalar("train/"+k, v, i+1)
            print(json.dumps(stats, allow_nan=False), file=log, flush=True)
            if (i+1) % 8 == 0 or i+1 == args.updates:
                checkpoint().save(out/f"actor-{i+1:04d}.npz")
    print(json.dumps(stats))


if __name__ == "__main__":
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=20261223)
    parser.add_argument("--jobs", type=int, default=min(24, os.cpu_count() or 1))
    parser.add_argument("--episodes", type=int, default=24)
    parser.add_argument("--updates", type=int, default=48)
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cuda")
    parser.add_argument("--hz", choices=[100, 200], type=int, default=100)
    parser.add_argument("--difficulty", type=float, default=.9)
    parser.add_argument("--wheel", type=float, default=2.)
    channel = parser.add_mutually_exclusive_group()
    channel.add_argument("--trim", action="store_true")
    channel.add_argument("--gimbal", type=float, default=.5)
    train(parser.parse_args())
