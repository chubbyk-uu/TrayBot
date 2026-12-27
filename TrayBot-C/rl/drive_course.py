"""手柄课程。只生成 100 Hz 设备映射后的 SI 指令，整形留给车上的控制器。"""

import math
import random

TRAIN = 2_100_000_000
DEV = 2_120_000_000
QUOTA = dict(slope=8, cross=6, edge=6, traverse=6, flat=8, park=8, stress=6)
DESIGNS = [(h, m) for h in range(630, 1031, 100) for m in ("fixed_mass", "linear_density")]


def limits(sport):
    return (1.9, 2.) if sport else (1.2, .6)


def tick(seconds):
    return 10 * round(seconds * 100)


def approach(rng, maneuver, side, sport, level):
    """同一入射速度下，按路程安排转向。实际触发位置由闭环决定。"""
    vmax, wmax = limits(sport)
    v = vmax * rng.uniform(.86, 1.) * (.8 + .2 * level)
    k = [[0, 0, 0], [400, v, 0]]
    # 2.5 m to the hill, 6 m to its summit. End before the next station.
    end = tick(1.1 + 10.2 / v)
    if maneuver in ("stop", "restart"):
        t = tick(.85 + rng.uniform(3.45, 4.) / v)
        k.append([t, 0, 0])
        if maneuver == "restart":
            k.extend([[t + 3000, v, 0], [end + 3000, 0, 0]])
            end += 3000
        else:
            end = t + 10000
    else:
        if maneuver != "straight":
            at = {"entry": 1.45, "middle": 3.2, "crest": 5., "diagonal": 3.8,
                  "shoulder": 2.15, "exit": 8.}[maneuver]
            t = tick(1.05 + (at + rng.uniform(-.28, .28)) / v)
            # Offset after two opposite arcs is approximately v * w * duration².
            q = min(wmax, .85) * rng.uniform(.76, 1.)
            offset = {"shoulder": 1.48, "diagonal": .26, "exit": .32}.get(maneuver, .78)
            span = tick(math.sqrt(offset / (q * v)))
            k.extend([[t, v, side*q], [t + span, v, -side*q], [t + 2*span, v, 0]])
            end = max(end, t + 2*span + 100)
        k.append([end, 0, 0])
    return k, math.ceil(end / 1000) + 4


def traverse(rng, side, sport, level):
    # Turn from the central apron into the lanes, steer twice and return.
    v = (.82 + .18 * level) * rng.uniform(.85, 1.) * limits(sport)[0]
    q = rng.uniform(.45, .6) if not sport else rng.uniform(.68, 1.02)
    quarter = tick(math.pi / (2*q))
    t = tick(rng.uniform(1.5, 3.5))
    k = [[0, 0, 0], [400, v, 0], [t, v, side*q], [t + quarter, v, 0]]
    t += quarter
    for dist, sign in [(7, 1), (14, -1)]:
        a = t + tick(dist/v)
        k += [[a, v, sign*.31], [a + 700, v, -sign*.31], [a + 1400, v, 0]]
    t += tick(20/v)
    end = t + 2*quarter + tick(19/v)
    k += [[t, v, side*q], [t + 2*quarter, v, 0], [end, 0, 0]]
    return k, math.ceil(end / 1000) + 5


def case(group, i, seed, sport, side, design, *, fixed, level=1., phase=0):
    rng = random.Random(seed)
    height, mode = design
    v, w = limits(sport)
    w *= side
    lane = None
    rank = rng.randint(1, 1 + round(2*level))
    more = {}
    seconds = 16
    if group in ("slope", "cross", "edge"):
        if group == "slope":
            lane = 1
            task = ("straight", "entry", "middle", "crest", "shoulder", "shoulder", "stop", "restart")[i]
        elif group == "cross":
            lane = 2
            task = ("straight", "entry", "diagonal", "middle", "shoulder", "shoulder")[i]
        else:
            lane = 6 + i//2
            # The pit is twice as deep as a step at the same station.
            if lane == 8:
                rank = 1
            task = ("straight", ("diagonal" if phase % 2 else "exit"))[i % 2]
        k, seconds = approach(rng, task, side, sport, level)
    elif group == "traverse":
        lane = 0
        task = "return"
        k, seconds = traverse(rng, side, sport, level)
    elif group == "flat":
        task = ("brake", "reverse", "turn", "slalom", "slalom", "continuous", "continuous", "continuous")[i]
        if i < 2:
            k = [[0, 0, 0], [400, v, 0], [4800, -v if i else 0, 0], [8000, 0, 0]]
        elif i < 5:
            k = [[0, 0, 0], [400, v, 0], [3600, v, w], [5500, v, -w if i > 2 else 0],
                 [7400, v, 0], [9500, 0, 0]]
        else:
            seconds = rng.choice([30, 48, 64])
            k = [[0, 0, 0]]
            t = 400
            while t < 1000*(seconds-5):
                k.append([t, v*rng.uniform(-1, 1), w*rng.uniform(-1, 1)])
                t += rng.randrange(200, 2400, 10)
            k.append([1000*(seconds-4), 0, 0])
    elif group == "park":
        task = ("hold", "push", "push", "restart", "restart", "stop", "stop", "stop")[i]
        k = [[0, 0, 0]]
        if i == 0:
            seconds = 128
        elif i < 3:
            more.update(push=[side * (1.1 if i == 1 else 0), side * (.65 if i == 2 else 0)], onset_ms=4000)
        elif i < 5:
            k += [[500, v, 0], [3200, 0, 0], [8000, -v*.75, .3*w], [11000, 0, 0]]
        else:
            lane, rank = 1, i - 4
            k, seconds = approach(rng, task, side, sport, level)
    elif group == "stress":
        task = ("grip", "load", "impulse", "steep", "high_step", "deep_groove")[i]
        if i < 3:
            k = [[0, 0, 0], [400, v, 0], [6000, v, w*.55], [7600, v, 0], [9500, 0, 0]]
            if i == 2:
                more.update(push=[3.5*side, 0], onset_ms=5000)
            else:
                more["challenge"] = {"payload_kg": 3.} if i else {"wheel_mu": .1}
        else:
            lane, rank = (1, 6, 7)[i-3], 4 + phase%2
            k, seconds = approach(rng, "straight", side, sport, level)
    else:
        raise ValueError(group)
    if lane is not None:
        other = [j for j in range(1, 6) if j != rank]
        rng.shuffle(other)
        more.update(spawn=lane, station_order=[rank, *other])
    return dict(kind="arena" if lane is not None else "flat", group=group, task=task,
                sport=sport, seed=seed, height=height, mode=mode, fixed=fixed,
                deck="level" if fixed else "learned", speed=0., tilt=0., seconds=seconds,
                source="command", knots=k, **({"challenge": {}} | more))


def plan(bank, *, fixed, level=1.):
    """48 路独立物理实例。编号只分配训练随机数，不读取实录或评测清单。"""
    if not 0 <= level <= 1 or not 0 <= bank < 100000:
        raise ValueError("course range")
    out = []
    rng = random.Random(TRAIN + 48 * bank)
    designs = DESIGNS * 4 + [DESIGNS[(bank+i) % 10] for i in range(8)]
    rng.shuffle(designs)
    for group, n in QUOTA.items():
        for i in range(n):
            sport = bool((i + bank) % 2)
            side = (-1)**(i + bank//2)
            out.append(case(group, i, TRAIN+48*bank+len(out), sport, side, designs.pop(),
                            fixed=fixed, level=level, phase=bank//4))
    return out
