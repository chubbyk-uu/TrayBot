"""关探索复核相邻速度及原生策略对轮速增量的修改量。无控制器分支选择。"""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np
import v76_native
from e6 import ROOT, problems
from v75f_eval import neighbors
from v761b_eval import measure, roads
from v76pure_eval import save
from v76pure_sample import CHASSIS, ROAD, Sampler, inputs, metrics
from v76res_check import BASE


def fixed_mpc(workers):
    """V2.1 drives only the wheels. Match the PPO fixture and both deck commands."""
    cases = [(name, dict(spec, half=half, profile=deck))
             for half, deck in product((False, True), ("level", "follow"))
             for name, spec in roads()]
    plan = json.dumps([spec for _, spec in cases])
    metrics = json.loads(v76_native.fixed_mpc(str(ROOT), plan, workers))
    rows = []
    for (name, s), m in zip(cases, metrics, strict=True):
        issues = problems(m)
        assert m["valid"] and m["pass"] == (not issues) and m["ball_peak_mm"] < 1.e-6
        rows.append(dict(half=s["half"], profile=s["profile"], id=name, kind=s["kind"],
                         seed=s["seed"], v_ref=s["speed"], end=m["end"], seconds=m["duration_s"],
                         passed=m["pass"], issues="|".join(issues), speed=m["speed_mae"],
                         yaw=m["yaw_mae"], stop=m["stop_mae"], lean=m["max_tilt_deg"]))
    assert len(rows) == 192
    for half, deck in product((False, True), ("level", "follow")):
        g = [r for r in rows if r["half"] == half and r["profile"] == deck]
        print("MPC", half, deck, sum(r["passed"] for r in g), sum(r["end"] == "time" for r in g))
    return rows


def near(w, label, workers):
    def run(job):
        half, profile, case = job
        spec = dict(case, pure=True)
        shift = spec.pop("shift")
        r = measure((None, label, w, half, profile, f"{spec['kind']}/{spec['seed']}", spec))
        return dict(shift=shift, **r)

    jobs = product((False, True), ("level", "follow"), neighbors())
    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(run, jobs))
    assert len(rows) == 288
    for half, deck in product((False, True), ("level", "follow")):
        group = [r for r in rows if r["half"] == half and r["profile"] == deck]
        print(label, half, deck, sum(r["passed"] for r in group), sum(r["end"] == "time" for r in group))
    return rows


def corrections(w):
    import torch
    from v761_eval import actor

    # This audit records the requested post-gate correction before target limits.
    # The separate closed-loop evaluations already include all actuator dynamics.
    designs = product((630, 730, 830, 930, 1030), ("fixed_mass", "linear_density"))
    flat = [dict(kind="flat", seed=1683000000+i*3+j, speed=v, height=h, mode=mode)
            for i, (h, mode) in enumerate(designs) for j, v in enumerate((.3, 1.2, 3.))]
    items = [dict(fixed=True, seconds=16, tilt=0., height=830, mode="fixed_mass", challenge={})
             | s for s in flat + [r for _, r in roads() if r["kind"] in ("step","pit","groove")]]
    rows = Sampler(items).collect(w, count=800)
    m, x = metrics(rows), inputs(rows)
    likelihood_mean = x["mean"][..., :2]
    np.testing.assert_array_equal(likelihood_mean, x["action"][..., :2])
    g = -np.expm1(-25*(m["ref_v"]**2 + m["ref_w"]**2))
    request = 6*g[..., None]*likelihood_mean
    # The stored feed is the final increment after both target limits. Only
    # subtract the residual where neither limiter can have changed the sum.
    effective = 12*x["wheel"]
    interior = ((np.abs(effective) < 11.9999).all(-1)
                & (np.abs(x["target"][..., :2]) < 41.9999).all(-1))
    with torch.no_grad():
        base_net = actor(w[:CHASSIS])
        u = base_net(torch.from_numpy(x["chassis"][interior]).double())
        expected = 12*torch.tanh(.5*u).numpy()
    np.testing.assert_allclose(effective[interior] - request[interior], expected, atol=1.e-4)
    result = []
    for i, spec in enumerate(items):
        n = int(np.sum(m["episode"][i] == 0))
        k = np.flatnonzero(m["front"][i, :n])
        if spec["kind"] == "flat":
            windows = [("launch", 100, 225), ("cruise", 300, 550), ("stop", 750, 800)]
        elif len(k):
            start = int(k[0])+1
            windows = [("approach", start-25, start), ("impact", start, start+10),
                       ("recover", start+10, start+40)]
        else:
            windows = [("no_entry", 0, n)]
        for name, begin, end in windows:
            window = slice(max(0, begin), min(n, end))
            d = request[i, window]
            if not len(d):
                continue
            u = effective[i, window, 0]
            valid = interior[i, window]
            base = u[valid] - d[valid, 0]
            assert (np.abs(base) <= 12.0001).all()
            result.append(dict(**{k:spec[k] for k in ("kind","height","mode","seed","speed")},
                               window=name, steps=len(d), full=len(d)==end-begin,
                               common=d[:,0].mean(), diff=d[:,1].mean(),
                               common_rms=np.sqrt(np.mean(d[:,0]**2)), diff_rms=np.sqrt(np.mean(d[:,1]**2)),
                               peak=np.abs(d).max(), effective_common=u.mean(),
                               effective_rms=np.sqrt(np.mean(u**2)), interior_steps=int(valid.sum()),
                               base_common=base.mean() if len(base) else None))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=12)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--base-only", action="store_true")
    mode.add_argument("--mpc", action="store_true")
    args = parser.parse_args()
    root = args.out
    a = np.load(BASE)
    if args.mpc:
        save(root / "mpc-fixed.tsv", fixed_mpc(args.workers))
    elif args.base_only:
        save(root / "neighbors-base.tsv", near(a, "1a", args.workers))
    else:
        from v76pure_report import read
        prev = read(root / "neighbors-base.tsv")
        w = np.load(root / "road/batch-3250/ema.npy")
        assert w.shape == (CHASSIS+ROAD,)
        np.testing.assert_array_equal(w[:CHASSIS], a)
        new = near(w, "1b-Res", args.workers)
        for p, q in zip(prev, new, strict=True):
            assert all(p[k] == str(q[k]) for k in ("half","profile","seed","shift","v_ref"))
        save(root / "neighbors.tsv", prev + new)
        save(root / "residual.tsv", corrections(w))
