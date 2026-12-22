"""冻结学生生成独立完整局，所有 Critic 共用同一批样本。"""
import argparse
import json
from pathlib import Path

import numpy as np

from bc_data import check_split, plan
from e0 import new_run_target
from returns_v4 import GAMMA, discount, rewards
from v4 import baseline, roll

SIGMA = (.02,.02,.01,.01)
BATCHES = 32


def run(out):
    out.mkdir(parents=True)
    splits = {"value":plan("value",BATCHES),"valuecheck":plan("valuecheck",2)}
    check_split(splits["value"]+splits["valuecheck"])
    rng = np.random.default_rng(1400003)
    w=baseline()
    with (out/"episodes.jsonl").open("x") as log:
        for split, cases in splits.items():
            for start in range(0,len(cases),24):
                part=cases[start:start+24]
                b=roll(part,w,rng,SIGMA)
                r=rewards(b)
                x,y,group=[],[],[]
                for j,(c,row) in enumerate(zip(part,b.rows,strict=True)):
                    if row["cut"]:
                        raise ValueError("预热需要完整局")
                    n=row["decisions"]
                    g=discount(r[j,:n],GAMMA)
                    # Stagger the stride across episodes. Validate on every decision.
                    use=slice((j+start//24)%4,None,4) if split=="value" else slice(None)
                    x.append(b.states[j,:n][use])
                    y.append(g[use])
                    group.extend([j+start]*len(y[-1]))
                    print(json.dumps(dict(split=split,**c,end=row["end"],decisions=n,ret=float(g[0]),
                                    reward=float(r[j,:n].sum()),passed=row["pass"]),allow_nan=False),file=log)
                np.savez(out/f"{split}-{start//24:02}.npz",x=np.vstack(x),g=np.concatenate(y),group=np.array(group))
                del b,x,y
    print("complete",sum(map(len,splits.values())),"episodes")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out",type=Path,required=True)
    a=ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.out)
