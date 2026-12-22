"""E3 只在相同训练局上比较价值网络。以整局留出的实际折扣回报评价。"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn
import torch.nn.functional as F

from bc_eval import table
from e0 import new_run_target
from v4 import OBS, PRIV, Student
from value_data import BATCHES

VARIANTS = ("basic","A","B","C","D")
SCALE = 2.


class Value(nn.Module):
    def __init__(self, variant):
        super().__init__()
        if variant not in VARIANTS:
            raise ValueError("未知 Critic")
        self.variant=variant
        extra=24 if variant=="basic" else PRIV
        self.size=OBS+extra
        # Construct the same observation permutation without sharing any actor weights.
        template=Student(bounded=True)
        indices=torch.arange(extra)+OBS
        signs=torch.ones(extra)
        signs[[1,3,12,18,21]]=-1
        indices[4:8]=OBS+torch.tensor([5,4,7,6])
        if extra==PRIV:
            signs[[34,38]]=-1
            indices[35:37]=OBS+torch.tensor([36,35])
        self.register_buffer("order",torch.cat((template.order,indices)))
        self.register_buffer("sign",torch.cat((template.sign,signs)))
        layers=[]
        prev=self.size
        for h in ([256,256,128] if variant in ("C","D") else [256,256]):
            layers.append(nn.Linear(prev,h))
            if variant in ("B","D"):
                layers.append(nn.LayerNorm(h))
            layers.append(nn.Tanh())
            prev=h
        layers.append(nn.Linear(prev,1))
        self.net=nn.Sequential(*layers)

    def reflect(self,x):
        return x.index_select(-1,self.order)*self.sign

    def forward(self,x):
        s=x[...,:self.size]
        return (.5*SCALE)*(self.net(s)+self.net(self.reflect(s))).squeeze(-1)


def stats(g,v):
    if len(g)==0:
        return dict(n=0,mc_ev="NA",bias="NA",mae="NA",rmse="NA")
    y=g.astype(float)
    err=v-y
    return dict(n=len(y),mc_ev=1-np.var(err)/np.var(y) if np.var(y)>1e-10 else "NA",
                bias=err.mean(),mae=abs(err).mean(),rmse=np.sqrt(np.mean(err**2)))


def read(folder,split,k):
    with np.load(folder/f"{split}-{k:02}.npz") as p:
        return [torch.from_numpy(p[a]).cuda() for a in ("x","g","group")]


def validation(folder):
    x,g,group=[torch.cat(a) for a in zip(*(read(folder,"valuecheck",k) for k in range(2)))]
    cases=[r for r in map(json.loads,(folder/"episodes.jsonl").read_text().splitlines()) if r["split"]=="valuecheck"]
    kinds=np.array([c["spec"]["kind"] for c in cases])[group.cpu().numpy()]
    early=np.array([c["end"]!="time" for c in cases])[group.cpu().numpy()]
    masks=dict(all=np.ones(len(g),bool),complete=~early,early=early)
    masks.update({k:kinds==k for k in np.unique(kinds)})
    return x,g.cpu().numpy(),masks


@torch.no_grad()
def evaluate(net, valid):
    x,g,masks=valid
    v=torch.cat([net(a) for a in x.split(8192)]).cpu().numpy()
    return [dict(group=k,**stats(g[m],v[m])) for k,m in masks.items()]


def setup():
    torch.set_num_threads(1)
    torch.backends.cuda.matmul.allow_tf32=False
    torch.use_deterministic_algorithms(True)


def run(data,out):
    setup()
    out.mkdir(parents=True)
    valid=validation(data)
    models=[]
    for variant in VARIANTS:
        torch.manual_seed(1400004)
        net=Value(variant).cuda()
        opt=torch.optim.Adam(net.parameters(),lr=.0006,fused=True)
        models.append((net,opt))
    history=[]
    generator=torch.Generator(device="cuda").manual_seed(1400005)
    for k in range(BATCHES):
        x,g,_=read(data,"value",k)
        for _ in range(5):
            for j in torch.randperm(len(x),device="cuda",generator=generator).split(1024):
                a,y=x[j],g[j]
                for net,opt in models:
                    opt.zero_grad(set_to_none=True)
                    loss=F.smooth_l1_loss(net(a)/SCALE,y/SCALE,beta=.25)
                    loss.backward()
                    torch.nn.utils.clip_grad_norm_(net.parameters(),1.,error_if_nonfinite=True)
                    opt.step()
        if (k+1)%4==0:
            for net,_ in models:
                rows=evaluate(net,valid)
                history.extend(dict(variant=net.variant,batches=k+1,**r) for r in rows)
                if k+1==BATCHES:
                    torch.save(dict(variant=net.variant,net=net.state_dict()),out/f"{net.variant}.pt")
                    print(net.variant,rows[0])
    table(out/"value.tsv",history)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    a=ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.data,a.out)
