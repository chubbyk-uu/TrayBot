"""第二轮 DAgger 复核。关闭累计航向列、检查逐拍反向出力，按正式窗口核对跟速误差。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from bc_eval import road, table, weights
from dagger import SEEDS, source_model
from dagger_second import MODES
from diagnose_dagger import modes
from e0 import STAND, load_plan, new_run_target
from eval_dagger import scores
from student import CAPS, CHANNELS, FRAMES, SIZE, native, sample


def oscillation(p, half, path):
    rows, batch, log = sample([dict(STAND["spec"], half=half)], stand=True, trace=True, **p)
    if rows[0]["end"] != "time":
        raise RuntimeError("无法截取完整站立窗口")
    x = batch[0, 2400:, :-4].copy()
    request = log[12000::5, 1:5]
    np.testing.assert_array_equal(native.student_infer(p["weights"], x)*CAPS, request)
    # Only recompute outputs on fixed states. Never feed a modified frame to the plant.
    age = [i*CHANNELS+j for i in range(FRAMES) for j in range(37, 41)]
    np.testing.assert_array_equal(x[:, age], np.tile((np.arange(len(x))%2)[:, None], (1, len(age))))
    changed = []
    for phase in (0, 1):
        x[:, age] = phase
        changed.append(modes(native.student_infer(p["weights"], x)*CAPS))
    u = modes(request)
    result = dict(ball_mm=rows[0]["ball_rms_mm"])
    for j, key in ((1, "diff"), (3, "roll")):
        v = u[:, j]-u[:, j].mean()
        result[key+"_request_ac"] = v.std()
        result[key+"_lag1"] = np.corrcoef(v[1:], v[:-1])[0, 1]
        result[key+"_age_delta_rms"] = np.sqrt(np.mean((changed[0][:, j]-changed[1][:, j])**2))
    np.savez_compressed(path, log=log[12000:], decisions=batch[0, 2400:])
    return result


def speed(case, expected, p):
    rows, _, log = sample([case["spec"]], trace=True, **p)
    if rows[0] != expected:
        raise ValueError("跟速复测与原轨迹不一致")
    # Evaluation::onFrame uses previousForward during [4.5, 5.8) seconds.
    error = log[4499:5799, 21]-case["spec"]["speed"]
    np.testing.assert_allclose(abs(error).mean(), expected["speed_mae"], rtol=1e-10)
    return dict(id=case["id"], speed_mae=abs(error).mean(), underspeed=np.maximum(-error, 0).mean(),
                overspeed=np.maximum(error, 0).mean(), first_mae=abs(error[:500]).mean(),
                last_mae=abs(error[500:]).mean(), entry_s=expected["road"]["entry_s"],
                entry_mps=expected["road"]["entry_mps"], target=case["spec"]["speed"])


def run(root, out, jobs):
    plan = load_plan()
    muted, checks, failures = [], [], []
    (out/"traces").mkdir(parents=True)
    for seed in SEEDS:
        for mode in ("taper", *MODES):
            name = f"{mode}-{seed}"
            model = source_model(seed, "dagger2") if mode == "taper" else root/"models"/name/"bc-0060.npz"
            p = weights(model)
            for half in (False, True):
                key = dict(seed=seed, mode=mode, half=half)
                path = out/"traces"/f"{name}-{half}.npz"
                checks.append(dict(**key, **oscillation(p, half, path)))
                if mode != "heading":
                    continue
                # Removing only the extra first-layer column preserves all 284 original inputs.
                specs = [dict(c["spec"], half=half) for c in plan]
                reports, _, _ = sample(specs, p["weights"][:SIZE], 200, jobs=jobs)
                for c, r in zip(plan, reports, strict=True):
                    muted.append(dict(**key, **road(r, c["id"]), max_abs_y_m=r["road"]["max_abs_y_m"]))
                if not half:
                    results = scores(root/"new-normal"/(name+"-bc-0060"))
                    failed = [c for c in plan if not results[c["id"]]["pass"] and results[c["id"]]["end"] == "time"]
                    def measure(c):
                        return speed(c, results[c["id"]], p)
                    with ThreadPoolExecutor(jobs) as pool:
                        failures.extend(dict(**key, **row) for row in pool.map(measure, failed))
    for file, rows in (("muted", muted), ("oscillation", checks), ("speed", failures)):
        if rows:
            table(out/(file+".tsv"), [{k: v if v is not None else "NA" for k, v in r.items()} for r in rows])
    print(len(muted), "muted", len(checks), "stand", len(failures), "tracking")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", default=24, type=int)
    a = ap.parse_args()
    if not new_run_target(a.out) or not 1 <= a.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    run(a.run, a.out, a.jobs)
