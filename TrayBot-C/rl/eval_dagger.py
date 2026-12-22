"""E2.5-C 配对开发集、动作局部响应、抖动窗口与 S 弯残余偏航。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean

import numpy as np
import torch

from bc import WHEEL_EMA
from benchmark_student import replay as timing_replay, scenarios as timing_cases, tape
from bc_data import case, check_split, plan as training_plan
from bc_eval import table, weights
from dagger import BLOCKS, SEEDS, baseline, scenarios, source_model
from dagger_second import MODES
from diagnose_dagger import modes, peak
from e0 import ROOT, STAND, load_plan, new_run_target
from jitter import measure, student_trace
from student import CAPS, CHANNELS, FRAMES, HIDDEN, INPUTS, SIZE, Student, native, sample
from train_dagger import WEIGHTS
from torque_noise import VARIANTS
from vibration import high_band, response_tables


def scores(folder):
    rows = [json.loads(line) for line in (folder/"metrics.jsonl").read_text().splitlines()]
    if [r["id"] for r in rows] != [c["id"] for c in load_plan()]:
        raise ValueError("开发集不完整")
    return {r["id"]: r["metrics"] for r in rows}


def response(w, x, columns):
    a, b = x.copy(), x.copy()
    a[:, columns] += .01/8
    b[:, columns] -= .01/8
    return float((native.student_infer(w, a)-native.student_infer(w, b))[:, :2].mean()*400)


def motor_stats(u, vibration=False):
    result = high_band(u) if vibration else {}
    for name, series in zip(("common", "diff", "pitch", "roll"), modes(u).T, strict=True):
        result[name+"_ac"] = series.std()
        result[name+"_full_peak_hz"] = peak(series)
    return result


def windows(case, p, ref, full_band=False, vibration=False):
    rows, logs, cols = student_trace(case, p)
    r = rows[0]
    if r != dict(ref, id=case["id"]):
        raise RuntimeError(f"轨迹与开发集评分不一致 {case['id']}")
    log = logs[0]
    if case["spec"].get("maneuver") == "slalom":
        yaw = log[13000:, 22]
        return [], float(np.mean(abs(yaw))) if len(yaw) == 3000 else "NA"
    if case["id"].startswith("local/"):
        entry = r["road"]["entry_s"]
        starts = {"impact": round(1000*entry) if entry is not None else None}
    else:
        starts = {"idle": 1000, "cruise": 7000, "stop": 15000}
    metrics = []
    for phase, start in starts.items():
        item = dict(id=case["id"], phase=phase, end=r["end"], start_ms=start)
        if start is not None and start+1000 <= len(log):
            data, _ = measure(log, cols, start)
            item.update(data)
            if full_band:
                item.update(motor_stats(log[start:start+1000, cols["applied"]], vibration))
        metrics.append(item)
    return metrics, None


def timing(paths, keys=("mode", "seed")):
    # A common, independent plant trajectory isolates inference cost from driving outcomes.
    torch.set_num_threads(1)
    cases = timing_cases()[:1]
    requests, expected = tape(cases, 1)
    rows = []
    for mode, seed, path in paths:
        w = weights(path)["weights"]
        x, elapsed = timing_replay(cases, requests, expected, 1, 200, w, latency=True)
        full = len(w) == SIZE+HIDDEN+1
        net = Student(heading=len(w) > SIZE, accumulate=full, bounded=full and w[-1] == 2)
        flat = torch.from_numpy(w[:SIZE])
        if len(w) > SIZE:
            first = flat[:INPUTS*HIDDEN].view(HIDDEN, INPUTS)
            extra = torch.from_numpy(w[SIZE:SIZE+HIDDEN])
            flat = torch.cat((torch.column_stack((first, extra)).flatten(), flat[INPUTS*HIDDEN:]))
        torch.nn.utils.vector_to_parameters(flat, net.net.parameters())
        np.testing.assert_array_equal(net.export(), w)
        with torch.no_grad():
            y = net(torch.from_numpy(x[0, :, :-4])).numpy()
        error = float(abs(y-x[0, :, -4:]).max())
        if not error < 2e-5:
            raise ValueError("原生与 PyTorch 推理不一致")
        p50, p99 = np.percentile(elapsed[1000::5, 1], (50, 99))
        rows.append(dict({keys[0]: mode, keys[1]: seed}, max_error=error, median_us=p50, p99_us=p99))
    return rows


def stand_sweep(paths, out, jobs, vibration=False):
    # The first 24 cases were part of DAgger. Keep the new 24 separate.
    tests = [case("stand2", i) for i in range(48)]
    check_split(training_plan("pilot", 1)+training_plan("train", BLOCKS)+training_plan("valid", 1)
                +scenarios()+scenarios("dagger2")+tests)
    entries = []
    for mode, seed, path in paths:
        policy = weights(path)
        for half in (False, True):
            specs = [dict(t["spec"], half=half) for t in tests]
            rows, states, _ = sample(specs, **policy, stand=True, jobs=jobs)
            saved = set()
            for i, (test, row) in enumerate(zip(tests, rows, strict=True)):
                group = "train" if i < 24 else "dev"
                if row["end"] != "time" and group not in saved:
                    result, _, trace = sample([specs[i]], **policy, stand=True, trace=True)
                    if result[0] != row:
                        raise RuntimeError("高度复测失败")
                    np.savez_compressed(out/f"{mode}-{seed}-{half}-stand-{i}.npz", trace=trace)
                    saved.add(group)
                # For the batched sweep retain the last 4 s of pre-limit 200 Hz requests.
                hf = {}
                if vibration:
                    hf = high_band(states[i, 2400:, -4:]*CAPS, fs=200)
                    if row["end"] != "time":
                        hf = dict.fromkeys(hf, "NA")
                entries.append(dict(mode=mode, seed=seed, half=half, group=group, id=test["id"],
                                    height=specs[i]["height"], mast=specs[i]["mode"], passed=row["pass"],
                                    **hf,
                                    **{k: row[k] if row[k] is not None else "NA" for k in
                                       ("end", "duration_s", "ball_rms_mm", "ball_peak_mm", "yaw_mae",
                                        "speed_mae", "stop_mae", "max_tilt_deg")}))
    table(out/"stand.tsv", entries)


def run(root, out, jobs, second=False, vibration=False):
    second = second or vibration
    trajectory = np.load(root/"demos/valid-200/x-0.npy", mmap_mode="r")[0]
    obs = trajectory[200:400]
    extended = np.column_stack((obs, native.student_heading(trajectory, 200, True)[200:400]))
    inst = [i*CHANNELS+j for i in range(FRAMES) for j in (26, 27)]
    plan = load_plan()
    paths = []
    road, stats, jitter, curves = [], [], [], []
    if second:
        control, variants = ("heading", VARIANTS) if vibration else ("taper", MODES)
        ref = ROOT/"reference"/("rl-e25e" if vibration else "rl-e25c")
        with (ref/"scores.tsv").open() as f:
            frozen = {(int(r["seed"]), r["half"] == "True", r["id"]): r
                      for r in csv.DictReader(f, delimiter="\t") if r["mode"] == control}
    else:
        control, variants = "bc", ("expert", *WEIGHTS)
        with (ROOT/"reference/rl-e22/scores.tsv").open() as f:
            frozen = {(r["model"], r["id"]): r for r in csv.DictReader(f, delimiter="\t")}
    for seed in SEEDS:
        for half in (False, True):
            step = "half" if half else "normal"
            if vibration:
                base = ref/f"heading-{seed}.npz"
            else:
                base = source_model(seed, "dagger2") if second else baseline(seed)
            ref_name = f"full-200-60-{seed}"+("-half" if half else "")
            folder = root/f"base-{step}"/f"{base.parent.name}-{base.stem}"
            original = scores(folder)
            for ident, r in original.items():
                old = frozen[seed, half, ident] if second else frozen[ref_name, ident]
                if (str(r["pass"]) != old["passed"] or r["end"] != old["end"]
                        or r["ball_rms_mm"] != float(old["ball_rms_mm"])):
                    raise ValueError("对照基线未能复现")
            for mode in (control, *variants):
                name = f"{mode}-{seed}"
                model_dir, scores_dir, mid_dir = ("expert", "expert", "expert-mid") if mode == "expert" else (
                    "models", "new", "intermediate")
                model = base if mode == control else root/model_dir/name/"bc-0060.npz"
                dest = folder if mode == control else root/f"{scores_dir}-{step}"/f"{name}-bc-0060"
                if not half:
                    paths.append((mode, seed, model))
                current = scores(dest)
                stand = json.loads((dest/"stand.json").read_text())
                p = weights(model)
                tag = dict(mode=mode, seed=seed, half=half)
                extra = {}
                if second:
                    rows, batch, trace = sample([dict(STAND["spec"], half=half)], stand=True, trace=True, **p)
                    if rows[0] != stand:
                        raise RuntimeError("站立轨迹复测失败")
                    extra = dict(stand_end=stand["end"])
                    if len(trace) == 16000:
                        extra.update(motor_stats(trace[12000:, 9:13], vibration))
                        if vibration:
                            np.savez_compressed(out/f"{name}-{step}-stand.npz", trace=trace[12000:],
                                                decisions=batch[0, 2400:])
                    if len(trace) != 16000:
                        np.savez_compressed(out/f"{name}-{step}-stand.npz", trace=trace)
                cases = [dict(c, spec=dict(c["spec"], half=half)) for c in plan
                         if c["spec"].get("maneuver") == "slalom" or not half and (
                            c["id"].startswith("local/") or c["id"].startswith("flat/")
                            and c["spec"].get("maneuver", "straight") in ("straight", "brake"))]
                turns = {}
                def replay(c):
                    return windows(c, p, current[c["id"]], second, vibration)
                with ThreadPoolExecutor(jobs) as pool:
                    for c, (metrics, yaw) in zip(cases, pool.map(replay, cases), strict=True):
                        if yaw is not None:
                            turns[c["id"]] = yaw
                        jitter.extend(dict(**tag, **r) for r in metrics)
                for ident, r in current.items():
                    road.append(dict(**tag, id=ident, base_pass=original[ident]["pass"], passed=r["pass"],
                        **{k: r[k] for k in ("end", "duration_s", "ball_rms_mm", "ball_peak_mm",
                                             "speed_mae", "yaw_mae", "stop_mae", "max_tilt_deg")},
                        positive_J=sum(r["cost"]["positive_J"]), exit_yaw_mae=turns.get(ident, "NA"),
                        **{k: r["road"][k] for k in ("max_abs_y_m", "off_map", "covered")}))
                ok = {k for k, r in current.items() if r["pass"]}
                old = {k for k, r in original.items() if r["pass"]}
                completed = [r for r in current.values() if r["end"] == "time"]
                x = extended if len(p["weights"]) > SIZE else obs
                stats.append(dict(**tag, stand=stand["pass"], stand_speed=stand["stop_mae"],
                    stand_yaw=stand["yaw_mae"], stand_rms_mm=stand["ball_rms_mm"],
                    complete=len(completed), passed=len(ok), won=len(ok-old), lost=len(old-ok),
                    **{k: sum(i.startswith(k) for i in ok) for k in ("flat", "mixed", "local", "disturb")},
                    **{k: mean(r[k] for r in completed) if completed else "NA"
                       for k in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae")},
                    gain_instant=response(p["weights"], x, inst), gain_ema=response(p["weights"], x, WHEEL_EMA),
                    sha256=hashlib.sha256(model.read_bytes()).hexdigest(), **extra))
                if half or mode == control:
                    continue
                for line in (model.parent/"curve.jsonl").read_text().splitlines():
                    log = json.loads(line)
                    e = log["epoch"]
                    if e == 1:
                        continue
                    mid = scores(root/mid_dir/f"{name}-bc-{e:04}") if e < 60 else current
                    curves.append(dict(mode=mode, seed=seed,
                        **{k: log[k] for k in ("epoch", "updates", "loss", "extra_draws", "total_draws")},
                        complete=sum(r["end"] == "time" for r in mid.values()),
                        passed=sum(r["pass"] for r in mid.values())))
    if len(jitter) != len(stats)//2*30:
        raise RuntimeError("抖动窗口数量不符")
    columns = max(jitter, key=len)
    jitter = [{k: r.get(k, "NA") if r.get(k) is not None else "NA" for k in columns} for r in jitter]
    for name, data in (("summary", stats), ("scores", road), ("jitter", jitter), ("curves", curves)):
        if second:
            keys = max(data, key=len)
            data = [{k: r.get(k) if r.get(k) is not None else "NA" for k in keys} for r in data]
        table(out/f"{name}.tsv", data)
    table(out/"timing.tsv", timing(paths))
    if second:
        stand_sweep(paths, out, jobs, vibration)
    if vibration:
        response_tables(paths, out)
    print(len(road), "cases", len(jitter), "windows", sum(r["ball_rms_mm"] != "NA" for r in jitter), "complete")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=16)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--second", action="store_true", help="与第一轮降权模型逐场配对")
    group.add_argument("--vibration", action="store_true", help="与第二轮累计航向模型逐场配对")
    a = ap.parse_args()
    if not new_run_target(a.out) or not 1 <= a.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    a.out.mkdir(parents=True)
    run(a.run, a.out, a.jobs, a.second, a.vibration)
