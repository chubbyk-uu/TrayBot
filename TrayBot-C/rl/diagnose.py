"""复测选定工况，分别检查轮端共模、差动和云台残差。逐步真值只写到诊断文件。"""
import argparse
import json
from pathlib import Path

import numpy as np

from batch import Batch, Policy, ROOT, native, scenarios


def components(policy):
    yield "baseline", None
    yield "full", policy
    # Projection on the output layer before the tanh torque limit.
    for name in ("wheels", "gimbal", "common", "differential"):
        w = policy.weights.copy()
        last = 4 * (native.latent + 1)
        for a in (w[-last:-4].reshape(4, -1), w[-4:]):
            if name != "gimbal":
                a[2:] = 0.
            if name == "gimbal":
                a[:2] = 0.
            elif name == "common":
                a[:2] = a[:2].mean(axis=0)
            elif name == "differential":
                a[:2] -= a[:2].mean(axis=0)
        yield name, Policy(w, policy.mirror, policy.rate_weighted)


def diagnose(args):
    out = args.out.resolve()
    if ROOT / "run" not in out.parents or out.exists():
        raise ValueError("请在 run 下指定新的输出目录")
    policy = Policy.load(args.actor)
    case = scenarios(args.split, args.seed, 1, start=args.index)[0]
    out.mkdir(parents=True)
    (out / "case.json").write_text(json.dumps(case, indent=2))
    for name, actor in components(policy):
        b = Batch([case], actor, record=True)
        m = b.metrics[0]
        (out / f"{name}.json").write_text(json.dumps(m, indent=2))
        n = m["decisions"]
        np.savez_compressed(out / f"{name}.npz", **b.trace, delta=b.delta[0, :n],
                            obs=b.obs[0, :n], decision_us=np.arange(n) * 5000)
        b.validate()
        print(name, m["end"], m["pass"], round(m["ball_peak_mm"], 3), "mm")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--actor", type=Path, required=True)
    parser.add_argument("--split", choices=("dev", "test"), required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--index", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    diagnose(parser.parse_args())
