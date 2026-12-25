"""固定球底盘从零同批训练，任何场景编号都只在离线配额中使用。"""
import math
import random

from v76pure_course import example

BANKS = 195
RAMP = 45
QUOTA = {"park": 12, "script": 9, "manual": 7, "slope": 8, "edge": 8, "disturbance": 4}
BASE = 1_690_000_000


def limits(batch):
    """Bound exploration before collecting a batch, never change it within a rollout."""
    f = min(1., max(0., (batch - 1500) / 6500))
    return tuple(math.exp((1-f)*math.log(x) + f*math.log(y))
                 for x, y in ((.19, .045), (.28, .065)))


def obstacle(s, group, slot, bank, level, rng):
    # Keep the four tray motions drawn by example(), replace only the road recipe.
    for key in ("grade", "sharp", "side", "length", "mm", "start", "yaw", "push", "onset_ms"):
        s.pop(key, None)
    s.update(seconds=16, challenge={})
    turn = (bank + 3*slot) % 6 == 3
    v = rng.uniform(.8, 1.2 + level*1.8)
    if group == "slope":
        # Through-runs, combined routes and hill stops have separate allocations.
        kind = ("uphill", "downhill", "uphill", "downhill", "uphill",
                "route", "route", ("uphill", "downhill")[bank % 2])[slot]
        if slot in (0, 1, 5):
            turn = False
            v = rng.uniform(1.2, 1.8) * (.6 + .4*level)
        steep = slot in (0, 5) or rng.random() < .30
        grade = rng.uniform(12 if steep else 2, 16 if steep else 12)
        s.update(grade=1 + level*(grade-1), length=rng.uniform(4, 8))
        if kind == "route":
            s.update(mm=rng.uniform(2, 4 + 11*level))
        if slot == 7:
            s.update(task="slope_stop", seconds=40, length=3.2*v)
            turn = False
    else:
        kind = ("step", "groove", "step", "groove", "step", "groove", "pit",
                ("wave", "rough")[bank % 2])[slot]
        if slot < 7:
            fast = slot < 2 or rng.random() < .42
            v = rng.uniform(1.05 + 1.45*level, 1.2 + 1.8*level) if fast else v
            side = rng.choice(("left", "right") if slot < 2 else ("left", "right", "both"))
            sharp = kind != "pit" and (slot < 2 or rng.random() < .55)
            if slot < 2:
                turn = False
            # Retain intermediate impacts even at full difficulty.
            maximum = 25 if kind == "step" else 50
            length = rng.uniform(.10, .15 + .15*level) if kind == "groove" else rng.uniform(.20, .45)
            s.update(side=side, sharp=sharp, length=length, mm=rng.uniform(3, 5+(maximum-5)*level))
        elif kind == "wave":
            s.update(length=rng.uniform(1., 2.), mm=rng.uniform(3, 6 + 24*level))
        else:
            s.update(length=rng.uniform(4, 6), mm=rng.uniform(2, 4 + 11*level))
    if s["seconds"] == 40:
        start = rng.uniform(5.8, 6.4)*v
    elif turn:
        v = max(v, 1.05)
        s.update(maneuver="turn", yaw=rng.choice([-1, 1])*rng.uniform(.35, .60))
        a = .8 if v <= 1.2 else 2.
        start = v*(rng.uniform(4.32, 4.62) - .5*(v/a + a/2))
    else:
        mix = min(1., level*2)
        start = (1-mix)*rng.uniform(.26, .56) + mix*v*rng.uniform(1.35, 2.8)
    if rng.random() < (.65 if kind == "route" else .24):
        s["challenge"]["payload_kg"] = rng.uniform(.25, 4.) * level
    s.update(speed=v, start=start, kind=kind,
             task="slope_stop" if s["seconds"] == 40 else ("turn_" if turn else "")+kind)


def plan(bank, stream=0):
    if not (0 <= bank < BANKS and stream in (0, 1, 2, 9)):
        raise ValueError("invalid joint course")
    level = min(1., bank/RAMP)
    base = BASE + stream*100_000 + bank*48
    specs = []
    for group, count in QUOTA.items():
        for j in range(count):
            seed = base + len(specs)
            rng = random.Random(seed + 1_000_000)
            # Shuffle each task across designs independently of its speed and terrain.
            k = count*bank+j
            design = (3*j + 7*bank + bank//10) % 10
            source = group
            if group in ("slope", "edge"):
                source = "single"
            if group == "manual" and j == 6 and bank % 3 == 2:
                source, k = "arena", bank//3
            if group == "script" and j < 3:
                k = 8 + (0, 3, 2)[j] + 16*(bank%4)
            if group == "disturbance":
                # A matched force/no-force pair, one rotating push and one grip sweep.
                k = 6*bank + (0, 1, 3 if bank % 2 else 4, 1)[j]
            s = example("1b", source, k, design, seed, level)
            s["group"] = group
            if group == "script" and j < 3:
                s["speed"] = rng.uniform(2.8, 3.2)*(.15+.85*level)
            if group in ("slope", "edge"):
                obstacle(s, group, j, bank, level, rng)
            if group == "disturbance":
                if j in (1, 2) and level < .3:
                    s["onset_ms"] = round(1000 + level/.3*(s["onset_ms"]-1000))
                if j == 3:
                    s.pop("push")
                    s.pop("onset_ms")
                    values = [mu + .45*(1-level) for mu in (.10, .20, .30, .35, .45)]
                    shift = bank % len(values)
                    s["friction"] = values[shift:]+values[:shift]
                    s["challenge"]["wheel_mu"] = s["friction"][0]
                    s.update(task="low_grip", speed=rng.uniform(.8, 1.2+1.8*level))
                    if bank % 2:
                        s.update(kind="rough", start=s["speed"]*rng.uniform(1.6, 2.4),
                                 length=rng.uniform(4, 6), mm=rng.uniform(2, 4 + 11*level))
            specs.append(s)
    for i, s in enumerate(specs):
        if s["task"] == "unforced":
            specs[i] = dict(specs[i+1], seed=s["seed"], push=[0., 0.], task="unforced",
                            pair=specs[i+1]["seed"])
    random.Random(base).shuffle(specs)
    return specs
