"""最后一轮 DAgger。只向 F1 原样本池补充新道路入障后的一秒。"""
import argparse
import json
from pathlib import Path

import numpy as np

import bc
from bc_data import check_split, masks, plan
from bc_eval import table, weights
from dagger import ROOT, SEEDS, training_rows
from dagger_second import SPLITS, phases, restore, verify_sources
from e0 import new_run_target
from shadow import collect, digest
from student import INPUTS, native
from torque_noise import TorqueNoise
from train_dagger import WEIGHTS, corrections


def gather(out, cases, seed):
    w = weights(ROOT/f"reference/rl-e25f/bounded-{seed}.npz")["weights"]
    xs, ws, notes = [], [], []
    for j in range(0, len(cases), 24):
        part = cases[j:j+24]
        b = collect(part, w, 24, record=False)
        for i, (c, r) in enumerate(zip(part, b.rows, strict=True)):
            x = b.states[i, :r["decisions"]]
            f = b.label(i)
            angle = native.student_heading(x[:, :INPUTS].copy(), 200, bounded=True)
            np.testing.assert_array_equal(x[:, INPUTS], angle)
            rows, tail, _ = training_rows(np.delete(x, INPUTS, axis=1), f, r)
            clean, recovery, _ = masks(f)
            t = f["t"][clean|recovery]
            start = r["road"]["entry_s"]
            # A failed approach still contributes its available labels up to termination.
            a = round(start*1e6) if start is not None else max(0, round(r["duration_s"]*1e6)-1000000)
            take = (t >= a) & (t < a+1000000)
            joined = np.column_stack((rows[:, :-4], angle[clean|recovery], rows[:, -4:]))[take]
            xs.append(joined)
            ws.append(np.array(WEIGHTS["taper"],"f")[tail[take]]*3)
            notes.append(dict(seed=seed,id=c["id"],end=r["end"],entry=start,labels=len(joined),sha256=digest(joined)))
    table(out/f"cases-{seed}.tsv",notes)
    return np.concatenate(xs), np.concatenate(ws)


def run(root, out):
    verify_sources(root)
    out.mkdir(parents=True)
    cases = [c for c in plan("dagger3",12) if c["spec"]["kind"] != "flat"]
    check_split(cases+sum((plan(s, n) for s,n in [("train",8),("valid",1),("dagger1",8),("dagger2",8),("stand2",1)]),[]))
    (out/"cases.jsonl").write_text("".join(json.dumps(c,sort_keys=True)+"\n" for c in cases))
    base = []
    for _, x, f in bc.chunks(root/"demos",200,"train"):
        clean, recovery, _ = masks(f)
        base.append(phases(x,f)[clean|recovery])
    budget = sum(map(len,base))
    logs = []
    for seed in SEEDS:
        extra, importance = gather(out,cases,seed)
        groups, angles = base.copy(), []

        def annotate(x, f, groups=groups, angles=angles):
            clean, recovery, _ = masks(f)
            groups.append(phases(x,f)[clean|recovery])
            angles.append(native.student_heading(x.copy(),200,bounded=True)[clean|recovery])

        old, bands = zip(*(corrections(root/k/str(seed),seed,v,annotate) for k,v in SPLITS.items()))
        data = np.concatenate(old)
        del old
        rows = np.vstack((np.column_stack((data[:, :-4],np.concatenate(angles),data[:, -4:])),extra))
        del data
        init = np.concatenate((np.ones(budget,"f"), np.array(WEIGHTS["taper"],"f")[np.concatenate(bands)],importance))
        adjusted = restore(np.concatenate([*groups,np.zeros(len(extra),dtype=int)]),init,budget)
        folder = out/f"recovery-{seed}"
        folder.mkdir()
        args = bc.parser().parse_args(["--data",str(root/"demos"),"--hz","200","--out",str(folder),
            "--recovery","--bounded","--seed",str(seed),"--every","15"])
        args.dagger = dict(mode="recovery",new=len(extra),factor=3,sigma=.03)
        bc.fit(args,(rows,adjusted[budget:]),original_weights=adjusted[:budget],perturb=TorqueNoise("noise",seed,"cuda"))
        del rows
        last = json.loads((folder/"curve.jsonl").read_text().splitlines()[-1])
        if last["updates"]!=17940 or last["total_draws"]!=36706080:
            raise RuntimeError("预算不符")
        logs.append(dict(seed=seed, extra=len(extra), **{k:last[k] for k in ("loss","updates","total_draws","order_sha256")}))
    table(out/"training.tsv",logs)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.run,a.out)
