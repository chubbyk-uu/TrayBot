"""E3/E4 共用的时间积分、终止和截断。时间列为秒，最后一列为峰值增量。"""
import numpy as np
from scipy.signal import lfilter

GAMMA = .998
LAMBDA = .98
FAILURE = 50.
FINISH = 2.


def running(cost):
    dt, speed, late, yaw, ball2, edge2, vel2, lean2, path, work, change2, stop, peak = np.moveaxis(cost,-1,0)
    integrated = (6*speed + 18*late + 3*yaw + ball2/.025**2 + 3*edge2/.05**2 +
                  .12*vel2/.5**2 + .25*lean2/.25**2 + 5*path + .001*work + 2*change2 + 8*stop)
    # Continuous costs were integrated in C++. Cap the rate, not the increment.
    rate = integrated / np.maximum(dt,1e-8)
    return -dt*rate/(1+rate/6) - 20*peak


def end_bonus(row):
    if not row["valid"] or row["end"]=="numeric":
        raise ValueError("无效仿真不进入训练")
    if row["end"]=="running" and row["cut"]:
        return 0.
    if row["end"]=="time" and not row["cut"]:
        return FINISH
    if row["end"] in ("rim","lost","fallen","tilt","off_map"):
        return -FAILURE
    raise ValueError("无法识别的终止类型")


def rewards(b):
    r = running(b.cost)
    for i,row in enumerate(b.rows):
        n = row["decisions"]
        if n<1 or abs(float(b.cost[i,:n,0].sum(dtype=float))-row["duration_s"])>1e-5:
            raise ValueError("奖励累计时长不符")
        r[i,n-1] += end_bonus(row)
    return r


def discount(x, gamma):
    return lfilter([1.],[1.,-gamma],x[::-1])[::-1].astype("f")


def gae(r, v, cut):
    # One episode only. A cutoff has an actual pre-reset final observation.
    if len(v)!=len(r)+1:
        raise ValueError("缺少末帧")
    delta = r-v[:-1]+GAMMA*v[1:]
    if not cut:
        delta[-1] = r[-1]-v[-2]
    a = discount(delta,GAMMA*LAMBDA)
    return a,a+v[:-1]
