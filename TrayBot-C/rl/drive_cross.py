"""只改变切入横坡的走线。动作按起点时间触发，不依赖车轮位置或接触。"""

import argparse
import math
from pathlib import Path
import random

from drive_course import DESIGNS, limits, tick
from drive_suite import manifest


def crossing(seed, sport, direction, rank, style, *, fixed=False, train=False):
    rng = random.Random(seed)
    v, w = limits(sport)
    if train:
        v *= rng.uniform(.8, 1.)
    q = min(.54 if not sport else .81, w)
    if train:
        q *= rng.uniform(.88, 1.06)
    speed_time = .4 + v / (2*(1.05 if sport else .8))
    k = [[0, 0, 0], [400, v, 0]]
    if style != "center":
        offset = {"inside": .77, "shoulder": 1.48, "cut": 1.92, "return": 1.58}[style]
        if train:
            offset += rng.uniform(-.21,.21)
        duration = tick(math.acos(1-offset*q/(2*v))/q)
        a = tick(speed_time + (1.85/v if style == "cut" else .14) +
                 (rng.uniform(-.28,.28) if train else 0.))
        k.extend([[a, v, direction*q], [a+duration, v, -direction*q],
                  [a+2*duration, v, 0.]])
        if style == "return":
            b = max(a+2*duration+100,tick(speed_time+5.5/v))
            k.extend([[b,v,-direction*q],[b+duration,v,direction*q],[b+2*duration,v,0.]])
    end = max(k[-1][0]+100,tick(speed_time+10.3/v))
    k.append([end,0.,0.])
    h, mode = rng.choice(DESIGNS) if train else (830, "fixed_mass")
    return dict(id=f"switch/{int(sport)}-{rank}-{style}-{direction}", seed=seed, sport=sport,
                group="switch", task=style, height=h, mode=mode, kind="arena", spawn=2,
                station_order=[rank, *[i for i in range(1,6) if i!=rank]],
                direction=direction, fixed=fixed, deck="level" if fixed else "learned",
                speed=0., tilt=0., challenge={}, source="command", knots=k, seconds=math.ceil(end/1000)+4)


def exercise(bank, *, fixed):
    if not 0 <= bank < 20000:
        raise ValueError("course range")
    # 36 regular approaches, 12 challenges. Include entry and exit shoulders.
    out = []
    for sport in (False,True):
        for direction in (-1,1):
            for rank in (1,2,3,4):
                for i in range(3):
                    task = ("inside","shoulder","cut","return")[(bank+i+rank)%4]
                    if i == 0 and rank == 1:
                        task = "center"
                    if rank == 4 and (i+bank)%2:
                        grade = 5
                    else:
                        grade = rank
                    out.append(crossing(2_108_000_000 + bank*48+len(out), sport, direction, grade, task,
                                        fixed=fixed, train=True))
    return out


def development():
    rows = []
    for sport in (False, True):
        for rank in (2, 3, 4, 5):
            for style in ("center", "inside", "shoulder","cut","return"):
                for direction in ((0,) if style=="center" else (-1,1)):
                    rows.append(crossing(2_121_000_000 + len(rows),sport,direction,rank,style))
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.parse_args().path.write_bytes(manifest(development()))
