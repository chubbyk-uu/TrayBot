"""E1 比较相同运动轨迹上的采样和 GPU 更新成本。不保存训练权重。"""
import argparse
import json
from pathlib import Path
from statistics import mean, median
import subprocess
import time

import numpy as np
import torch
from torch.nn import functional as F

from cuda_batch import CudaBackward
from e0 import new_run_target, rollout
from student import INPUTS, ROOT, Student, native, sample

SEED = 940000
KEYS = ("ball_rms_mm", "speed_mae", "yaw_mae", "stop_mae", "max_tilt_deg")
MB = 512


def scenarios():
    # New timing-only scenarios. No development or test trajectories for GPU updates.
    cases = []
    for i in range(24):
        s = dict(seed=SEED+100+i, speed=.95+.13*(i//6), kind="flat")
        side = ("left", "right", "both")[i//6 % 3]
        s.update([dict(maneuver="turn", yaw=(-1)**(i//6)*.4),
                  dict(kind="step", side=side, mm=14, length=.28),
                  dict(kind="downhill", grade=9, length=5.),
                  dict(kind="uphill", grade=9, length=5.),
                  dict(kind="rough", mm=13, length=5., drop=.04, jitter_us=1200),
                  dict(kind="route", grade=8, length=5., mm=10)][i % 6])
        cases.append(dict(id=f"timing/{i}", spec=s))
    return cases


def tape(cases, jobs):
    rows, logs, cols = rollout(cases, jobs)
    if any(r["end"] != "time" for r in rows):
        raise RuntimeError("计时轨迹不完整")
    expected = [[r[k] for k in KEYS] for r in rows]
    return np.ascontiguousarray(logs[:, :, cols["request"]]), expected


def replay(cases, requests, expected, jobs, hz, weights, latency=False):
    result, data, timing = native.student_timing_replay(
        str(ROOT), json.dumps([x["spec"] for x in cases]), weights, requests, jobs, hz, latency)
    if json.loads(result) != expected:
        raise RuntimeError("计时回放与原生控制轨迹不一致")
    return data, timing


def check_driver(model):
    cases = [dict(kind="flat", speed=1.2, seed=940001),
             dict(kind="rough", speed=1.3, seed=940002, lag_ms=3, mm=12, length=5.,
                  height=970, mode="linear_density", drop=.1)]
    checks = []
    for hz in (200, 250, 500):
        for ema in (False, True):
            reports, x, _ = sample(cases, model.export(), hz, jobs=2, ema=ema)
            data = np.concatenate([y[:r["decisions"]] for r, y in zip(reports, x, strict=True)])
            with torch.no_grad():
                y = model(torch.tensor(data[:, :INPUTS])).numpy()
            error = float(abs(y-data[:, INPUTS:]).max())
            if not error < 2e-5:
                raise RuntimeError("推理输出不一致")
            checks.append(dict(hz=hz, ema=ema, n=len(data), error=error,
                               end=[r["end"] for r in reports], durations=[r["duration_s"] for r in reports]))
    return checks


def latency(cases, requests, expected, net):
    results = []
    for hz in (200, 250, 500):
        data, t = replay(cases[:1], requests[:1], expected[:1], 1, hz, net.export(), True)
        with torch.no_grad():
            error = float(abs(net(torch.from_numpy(data[0, :, :INPUTS])).numpy()-data[0, :, INPUTS:]).max())
        if not error < 2e-5:
            raise RuntimeError("动态轨迹推理误差过大")
        # Exclude the first second, include nondecision history updates in cycle cost.
        period = 1000//hz
        t = t[1000:]
        groups = dict(infer=t[::period, 1], decision=t[::period, 0],
                      cycle=t[:, 0].reshape(-1, period).sum(axis=1))
        results.append(dict(hz=hz, error=error, **{k: np.percentile(v, [50, 99]).tolist()
                                                  for k, v in groups.items()}))
    return results


class Update:
    """A disposable, fixed-shape Actor update. Labels are synthetic, never teacher actions."""
    def __init__(self, model):
        self.model = model
        self.params = list(model.parameters())
        self.opt = torch.optim.Adam(self.params, lr=5e-5, fused=True)
        self.graph = CudaBackward(self.backward, self.params, (torch.zeros(MB, INPUTS+4, device="cuda"),))

    def backward(self, data):
        self.opt.zero_grad(set_to_none=True)
        mu = self.model.mean(data[:, :INPUTS])
        loss = F.smooth_l1_loss(mu.tanh(), data[:, INPUTS:], beta=.05) + 1e-4 * mu.square().mean()
        loss.backward()
        return torch.nn.utils.clip_grad_norm_(self.params, .5)

    def run(self, batch):
        data = torch.from_numpy(batch.reshape(-1, INPUTS+4)).cuda()
        data[:, INPUTS:] = torch.randn_like(data[:, INPUTS:])*.04
        order = torch.randperm(len(data), device="cuda")
        for ids in order.split(MB):
            mini = data.index_select(0, ids)
            if len(ids) == MB:
                self.graph.replay((mini,))
            else:
                self.backward(mini)
            self.opt.step()
        torch.cuda.synchronize()


def standalone(cases, jobs, repeats, net):
    """Identical zero output keeps the two untrained runs on the same trajectories."""
    weights = net.export()
    weights[-4*(net.net[-1].in_features+1):] = 0
    specs = [x["spec"] for x in cases]
    baseline = None
    times = []
    for i in range(-1, repeats):
        for hz in ((200, 250) if i % 2 == 0 else (250, 200)):
            start = time.perf_counter()
            results, data, _ = sample(specs, weights, hz, jobs)
            elapsed = time.perf_counter()-start
            steps = sum(r.pop("decisions") for r in results)
            if baseline is None:
                baseline = results
            if baseline != results or data[:, :, INPUTS:].any():
                raise RuntimeError("零输出对照的轨迹不同")
            if i >= 0:
                times.append(dict(hz=hz, repeat=i, seconds=elapsed, steps=steps,
                                  sim_s=sum(x["duration_s"] for x in results),
                                  early=sum(x["end"] != "time" for x in results)))
    return dict(times=times, end=[x["end"] for x in baseline],
                duration_s=[x["duration_s"] for x in baseline])


def monitor(path):
    return subprocess.Popen(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used",
                             "--format=csv,noheader,nounits", "-lms", "100"],
                            stdout=path, stderr=subprocess.STDOUT)


def run(out, jobs, repeats):
    torch.set_num_threads(1)
    torch.manual_seed(SEED)
    net = Student()
    cases = scenarios()
    requests, expected = tape(cases, jobs)
    report = dict(jobs=jobs, seed=SEED, gpu=torch.cuda.get_device_name(), torch=torch.__version__,
                  cases=cases, agreement=check_driver(net), latency_us=latency(cases, requests, expected, net))
    report["standalone"] = standalone(cases, jobs, repeats, net)
    (out/"checks.json").write_text(json.dumps(report, indent=2)+"\n")
    weights = net.export()
    update = Update(net.cuda())
    for hz in (200, 250):
        data, _ = replay(cases, requests, expected, jobs, hz, weights)
        update.run(data)
    rows = []
    with (out/"times.jsonl").open("x") as f:
        for i in range(repeats):
            for hz in ((200, 250) if i % 2 == 0 else (250, 200)):
                path = out/f"gpu-{i}-{hz}.csv"
                with path.open("x") as stream:
                    proc = monitor(stream)
                    try:
                        torch.cuda.reset_peak_memory_stats()
                        start = time.perf_counter()
                        data, _ = replay(cases, requests, expected, jobs, hz, weights)
                        mid = time.perf_counter()
                        update.run(data)
                        end = time.perf_counter()
                    finally:
                        proc.terminate()
                        proc.wait()
                samples = [int(line.split(",")[0]) for line in path.read_text().splitlines()
                           if line.split(",")[0].strip().isdigit()]
                if not samples:
                    raise RuntimeError(f"缺少 GPU 采样 {path}")
                steps = 16*hz*len(cases)
                row = dict(hz=hz, repeat=i, cases=len(cases), sim_s=16*len(cases), steps=steps,
                           sample_s=mid-start, update_s=end-mid, total_s=end-start, steps_s=steps/(end-start),
                           peak_mib=torch.cuda.max_memory_allocated()/2**20, gpu_n=len(samples),
                           gpu_mean=mean(samples), gpu_max=max(samples))
                print(json.dumps(row), file=f, flush=True)
                rows.append(row)
    update.model.export()  # reject nonfinite parameters
    for hz in (200, 250):
        values = {k: median(x[k] for x in rows if x["hz"] == hz)
                  for k in ("sample_s", "update_s", "total_s", "steps_s", "peak_mib", "gpu_mean", "gpu_max")}
        print(hz, json.dumps(values))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=24)
    parser.add_argument("--repeats", type=int, default=4)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48 or args.repeats < 1:
        parser.error("需要 run/ 下的新目录、1～48 个线程和正重复次数")
    args.out.mkdir(parents=True)
    run(args.out, args.jobs, args.repeats)
