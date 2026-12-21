"""V3-C 固定难度训练。默认只跑小规模实验。"""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import time
import warnings

import numpy as np
import torch
from torch.utils.tensorboard import SummaryWriter

from batch_c import PolicyC, Sample, ROOT, curriculum
from ppo_c import Agent, export


@contextmanager
def monitor_gpu(out, enabled):
    """Optional whole-device telemetry. Training timers use the monotonic clock."""
    if not enabled:
        yield
        return
    with (out/"gpu.csv").open("x") as data, (out/"gpu.log").open("x") as errors:
        gpu = torch.cuda.get_device_properties(torch.cuda.current_device())
        command = ["nvidia-smi", "-i", f"GPU-{gpu.uuid}", "-lms", "250",
                   "--query-gpu=timestamp,utilization.gpu,memory.used,power.draw",
                   "--format=csv,noheader,nounits"]
        try:
            proc = subprocess.Popen(command, stdout=data, stderr=errors)
        except OSError as exc:
            warnings.warn(f"GPU monitor disabled: {exc}")
            yield
            return
        try:
            yield
        finally:
            if proc.poll() is None:
                proc.terminate()
            proc.wait()
    if proc.returncode not in (0, -15) or not (out/"gpu.csv").stat().st_size:
        warnings.warn(f"GPU monitor failed, see {out/'gpu.log'}")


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
    monitor = getattr(args, "monitor_gpu", False)
    if monitor and args.device != "cuda":
        raise ValueError("GPU telemetry requires CUDA")
    reuse_forward = getattr(args, "reuse_forward", True)
    agent = Agent(args.device, cuda_graph=getattr(args, "cuda_graph", True))
    cap = .03 if args.trim else args.gimbal
    caps = (args.wheel, args.wheel, cap, cap)
    active = np.asarray(caps) > 0
    if not active.any() or not 0 <= args.wheel <= 4 or not 0 <= cap <= 1.5:
        raise ValueError("invalid action limits")
    meta = dict(vars(args), out=str(out), resume=str(args.resume) if args.resume else None,
                caps=caps, torch=torch.__version__, objective="V3-C2",
                actor_lr=agent.actor_lr, critic_lr=agent.critic_lr, minibatch=agent.minibatch,
                initial_std=agent.initial_std, active=np.flatnonzero(active).tolist(),
                gpu=torch.cuda.get_device_name() if args.device == "cuda" else None)
    meta.update(cuda_graph=agent.cuda_graph, reuse_forward=reuse_forward)
    first = 0
    if args.resume:
        config = json.loads((args.resume/"config.json").read_text())
        for key in ("objective", "seed", "episodes", "hz", "difficulty", "trim", "device",
                    "actor_lr", "critic_lr", "minibatch"):
            if config[key] != meta[key]:
                raise ValueError(f"resume mismatch: {key}")
        if tuple(config["caps"]) != caps:
            raise ValueError("resume mismatch: caps")
        state = torch.load(args.resume/"training.pt", weights_only=True, map_location="cpu")
        first = state["update"]
        if first != config["updates"] or not 0 < first < args.updates:
            raise ValueError("updates must exceed completed checkpoint count")
        agent.actor.load_state_dict(state["actor"])
        agent.critic.load_state_dict(state["critic"])
        with torch.no_grad():
            agent.log_std.copy_(state["log_std"])
        agent.optim.load_state_dict(state["optimizer"])
        rng.bit_generator.state = state["rng"]
        torch.set_rng_state(state["cpu"])
        if args.device == "cuda":
            torch.cuda.set_rng_state(state["cuda"])
    out.mkdir(parents=True)
    (out/"config.json").write_text(json.dumps(meta, indent=2))

    def checkpoint():
        return PolicyC(export(agent.actor), args.hz, caps, args.trim)

    # The checkpoint filename becomes visible only once the archive is complete.
    def save_policy(name):
        pending = out/"pending.npz"
        checkpoint().save(pending)
        pending.replace(out/f"{name}.npz")

    save_policy("initial")
    with (SummaryWriter(str(out/"events")) as writer, (out/"updates.jsonl").open("x") as log,
          monitor_gpu(out, monitor)):
        for i in range(first, args.updates):
            if args.device == "cuda":
                torch.cuda.reset_peak_memory_stats()
            start = time.monotonic()
            cases = curriculum(args.seed, i*args.episodes, args.episodes, args.difficulty)
            prefix = out/f"batch-{i:04d}"
            prefix.with_suffix(".json").write_text(json.dumps(cases, indent=2))
            noise = rng.standard_normal((len(cases), args.hz*7, 4), dtype=np.float32)*(agent.sigma()*active)
            batch = Sample(cases, checkpoint(), jobs=args.jobs, noise=noise, short=True,
                           reuse_forward=reuse_forward)
            sample_s = time.monotonic()-start
            prefix.with_suffix(".metrics").write_text(json.dumps(batch.metrics, allow_nan=False))
            batch.validate()
            update_start = time.monotonic()
            stats = agent.update(batch, caps)
            # update() has copied its result scalars back to the host.
            finish = time.monotonic()
            stats.update(update=i+1, sample_s=sample_s, sim_s=batch.duration, elapsed_s=finish-start,
                         update_s=finish-update_start, steps_per_s=stats["steps"]/(finish-start))
            if args.device == "cuda":
                stats["gpu_peak_mib"] = torch.cuda.max_memory_allocated()/2**20
            for k, v in stats.items():
                if k == "sigma":
                    for j, std in zip(meta["active"], v, strict=True):
                        writer.add_scalar(f"sigma/{j}", std, i+1)
                else:
                    writer.add_scalar("train/"+k, v, i+1)
            print(json.dumps(stats, allow_nan=False), file=log, flush=True)
            if (i+1) % 50 == 0 or i+1 == args.updates:
                save_policy(f"actor-{i+1:04d}")
    torch.save(dict(actor=agent.actor.state_dict(), critic=agent.critic.state_dict(),
                    log_std=agent.log_std.detach(), optimizer=agent.optim.state_dict(),
                    rng=rng.bit_generator.state, cpu=torch.get_rng_state(),
                    cuda=torch.cuda.get_rng_state() if args.device == "cuda" else None,
                    update=args.updates), out/"training.pt")
    print(json.dumps(stats))


if __name__ == "__main__":
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--reuse-forward", action=argparse.BooleanOptionalAction, default=True,
                        help="复用同一状态下已完成的 MuJoCo 位置和速度计算")
    parser.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=True,
                        help="在 CUDA 上重放固定大小的前反向计算")
    parser.add_argument("--monitor-gpu", action="store_true", help="用 nvidia-smi 记录整卡占用和功耗")
    parser.add_argument("--resume", type=Path, help="上一段训练目录，--updates 为累计更新次数，结果写入新的 --out")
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
