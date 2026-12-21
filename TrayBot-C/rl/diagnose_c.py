"""复放单场 V3-C，并按原生、四路、仅轮端、仅云台保留每步数据。"""
import argparse
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from batch_c import PolicyC, ROOT, Sample, scenarios


def diagnose(args):
    out = args.out.resolve()
    if ROOT/"run" not in out.parents or out.exists():
        raise ValueError("请在 run 下指定新目录")
    p = PolicyC.load(args.actor)
    case = scenarios(args.split, args.seed, 1, start=args.index)[0]
    out.mkdir(parents=True)
    (out/"case.json").write_text(json.dumps(case, indent=2))
    for name, policy in (("native", None), ("all", p),
                         ("wheels", replace(p, caps=(*p.caps[:2], 0., 0.))),
                         ("tray", replace(p, caps=(0., 0., *p.caps[2:])))):
        b = Sample([case], policy, record=True)
        m = b.metrics[0]
        (out/f"{name}.json").write_text(json.dumps(m, indent=2))
        n = m["decisions"]
        t = b.trace
        np.savez_compressed(out/f"{name}.npz", t_us=t[:, 0], base=t[:, 1:5], base_clip=t[:, 5:9],
                            request=t[:, 9:13], limited=t[:, 13:17], without_delta=t[:, 17:21],
                            applied=t[:, 21:25], rates=t[:, 25:29], qpos=t[:, 29:47], qvel=t[:, 47:],
                            decision_us=np.arange(n)*(1000000//b.hz), obs=b.obs[0, :n], mu=b.mean[0, :n],
                            delta=b.delta[0, :n], cost=b.cost[0, :n], trim=p.trim and policy is not None)
        b.validate()
        print(name, m["end"], m["pass"], round(m["ball_peak_mm"], 3), "mm", m["speed_mae"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--actor", type=Path, required=True)
    parser.add_argument("--split", choices=["dev", "test"], required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--index", type=int, required=True)
    diagnose(parser.parse_args())
