"""第二批固定的 Critic 验证局。单独报告提前失败，保留第一次验证的结论。"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from bc_data import plan, check_split
from bc_eval import table
from e0 import new_run_target
from v4 import roll, baseline
from value_data import SIGMA
from value_v4 import Value, VARIANTS, setup, stats
from returns_v4 import rewards, discount, GAMMA


def restore(path):
    state = torch.load(path,map_location="cpu",weights_only=True)
    critic = Value(state["variant"])
    critic.load_state_dict(state["net"])
    return critic.cuda()


@torch.no_grad()
def run(folder,out):
    setup()
    out.mkdir(parents=True)
    models={name:restore(folder/(name+".pt")) for name in VARIANTS}
    cases=plan("valuecheck",10)[48:]
    check_split(cases)
    rng=np.random.default_rng(1400006)
    w=baseline()
    returns,fail,labels,pred=[],[],[],{k:[] for k in models}
    with (out/"extra.jsonl").open("x") as f:
        for j in range(0,len(cases),24):
            part=cases[j:j+24]
            b=roll(part,w,rng,SIGMA)
            r=rewards(b)
            mask=np.arange(3200)[None,:]<b.lengths[:,None]
            x=torch.from_numpy(b.states[:,:-1][mask]).cuda()
            for name, model in models.items():
                pred[name].append(torch.cat([model(q) for q in x.split(8192)]).cpu().numpy())
            for i,row in enumerate(b.rows):
                n=row["decisions"]
                returns.append(discount(r[i,:n],GAMMA))
                fail.extend([row["end"]!="time"]*n)
                labels.extend([part[i]["spec"]["kind"]]*n)
                print(json.dumps(dict(**part[i],end=row["end"],decisions=n)),file=f)
            del b
    y=np.concatenate(returns)
    early=np.array(fail)
    masks=dict(all=np.ones_like(early),early=early,complete=~early)
    masks.update({k:np.array(labels)==k for k in sorted(set(labels))})
    table(out/"extra.tsv",[dict(variant=k,group=name,**stats(y[mask],np.concatenate(p)[mask]))
          for k,p in pred.items() for name,mask in masks.items()])
    print(len(cases),"episodes",int(early.sum()),"early steps")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--models",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    a=ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.models,a.out)
