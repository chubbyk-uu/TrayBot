"""固定工况和训练种子，比较常规路径与前向复用、CUDA Graph 的速度和数值结果。"""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
from statistics import mean
import subprocess
import sys

import torch

ROOT = Path(__file__).resolve().parents[1]


def verify(a, b):
    """The benchmark must fail on any trajectory, network or RNG mismatch."""
    left, right = [torch.load(d/"training.pt", map_location="cpu", weights_only=True) for d in (a, b)]
    for key in ("actor", "critic", "log_std", "optimizer", "cpu", "cuda", "update"):
        torch.testing.assert_close(left[key], right[key], rtol=0, atol=0)
    if left["rng"] != right["rng"]:
        raise ValueError("采样随机数状态不一致")
    for i in range(left["update"]):
        for ext in ("json", "metrics"):
            name = f"batch-{i:04d}.{ext}"
            if (a/name).read_bytes() != (b/name).read_bytes():
                raise ValueError(f"输入或逐场结果不同 {name}")
    timing = {"sample_s", "elapsed_s", "update_s", "gpu_peak_mib", "steps_per_s"}
    with (a/"updates.jsonl").open() as x, (b/"updates.jsonl").open() as y:
        for i, (r, s) in enumerate(zip(x, y, strict=True)):
            pair = [{k: v for k, v in json.loads(row).items() if k not in timing} for row in (r, s)]
            if pair[0] != pair[1]:
                raise ValueError(f"第 {i+1} 次更新结果不同")


def report(folder):
    rows = [json.loads(line) for line in (folder/"updates.jsonl").read_text().splitlines()]
    gpu = folder/"gpu.csv"
    samples = []
    if gpu.is_file():
        with gpu.open() as f:
            for row in csv.reader(f):
                if len(row) == 4 and row[1].strip().isdigit():
                    samples.append(int(row[1]))
    warm = rows[1:]
    elapsed = sum(r["elapsed_s"] for r in warm)
    return dict(warm_updates=len(warm), cold_s=rows[0]["elapsed_s"],
                sample_s=mean(r["sample_s"] for r in warm),
                update_s=mean(r["update_s"] for r in warm),
                elapsed_s=elapsed/len(warm), steps_s=sum(r["steps"] for r in warm)/elapsed,
                realtime=sum(r["sim_s"] for r in warm)/elapsed,
                peak_mib=max(r["gpu_peak_mib"] for r in rows), gpu_samples=len(samples),
                gpu_mean=mean(samples) if samples else None, gpu_max=max(samples, default=None))


def verify_course(jobs):
    """Compare all packed rollout channels, including padding and diagnostic costs."""
    from batch_c import PolicyC, Sample
    sys.path.insert(0, str(ROOT/"tools"))
    from course_cases import cases

    specs = [item["spec"] for item in cases()]
    actor = PolicyC.load(ROOT/"reference/rl-v3c2/B-0250.npz")
    results = {}
    for name, policy in (("base", None), ("B-0250", actor)):
        digest = hashlib.sha256()
        count = 0
        for i in range(0, len(specs), jobs):
            part = specs[i:i+jobs]
            normal, fast = [Sample(part, policy, jobs=jobs, reuse_forward=flag)
                            for flag in (False, True)]
            normal.validate()
            fast.validate()
            if normal.metrics != fast.metrics or normal._data.tobytes() != fast._data.tobytes():
                raise ValueError(f"{name} 从序号 {i} 开始的批次采样不同")
            digest.update(normal._data.data)
            count += int(normal.mask.sum())
        results[name] = dict(cases=len(specs), decisions=count, sha256=digest.hexdigest())
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=min(os.cpu_count() or 1, 24))
    parser.add_argument("--updates", type=int, default=8)
    parser.add_argument("--monitor-gpu", action="store_true")
    parser.add_argument("--verify-course", action="store_true", help="额外逐帧核对两组公开工况")
    args = parser.parse_args()
    folder = args.out.resolve()
    if ROOT/"run" not in folder.parents or folder.exists() or args.out.is_symlink():
        parser.error("需要 run/ 下的新目录")
    if not (1 <= args.jobs <= 128 and 3 <= args.updates <= 12500):
        parser.error("需要 1～128 个工作线程，至少 3 批，总计不超过 30 万局")
    folder.mkdir(parents=True)
    common = [sys.executable, "rl/train_c.py", "--jobs", str(args.jobs), "--episodes", "24",
              "--trim", "--seed", "20261227", "--updates", str(args.updates), "--difficulty", ".4"]
    if args.monitor_gpu:
        common.append("--monitor-gpu")
    runs = {}
    for hz in (100, 200):
        for fast in ((False, True) if hz == 100 else (True, False)):
            tag = ("fast" if fast else "plain") + str(hz)
            command = [*common, "--out", str(folder/tag), "--hz", str(hz)]
            if not fast:
                command.extend(["--no-cuda-graph", "--no-reuse-forward"])
            print(tag, flush=True)
            with (folder/f"{tag}.log").open("x") as out:
                subprocess.run(command, cwd=ROOT, stdout=out, stderr=subprocess.STDOUT, check=True)
            runs[tag] = report(folder/tag)
        verify(folder/f"plain{hz}", folder/f"fast{hz}")
        speedup = runs[f"fast{hz}"]["steps_s"]/runs[f"plain{hz}"]["steps_s"]
        print(f"{hz} Hz 逐批一致，吞吐量 {speedup:.2f} 倍", flush=True)
    if args.verify_course:
        tests = verify_course(args.jobs)
        (folder/"course.json").write_text(json.dumps(tests, indent=2)+"\n")
    (folder/"summary.json").write_text(json.dumps(runs, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
