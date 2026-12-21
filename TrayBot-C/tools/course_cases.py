"""D250 同场对照。只定义试验输入，不读取控制器、评分结果或历史成败。"""
import hashlib
import itertools
import json
import random
from collections import Counter

VERSION = "d250-1"
TIERS = ("regular", "challenge", "boundary")
SIDES = ("both", "left", "right")


def cases():
    rows = []
    counts = Counter()

    def add(family, kind, speed, **kwargs):
        key = (tier, family)
        counts[key] += 1
        spec = dict(kind=kind, speed=speed, seed=0)
        spec.update(kwargs)
        rows.append(dict(id=f"{tier}/{family}/{counts[key]:02d}", spec=spec))

    for tier in TIERS[:2]:
        hard = tier == "challenge"
        for v in ((2.2, 2.6, 3.) if hard else (.6, 1.2, 2.)):
            add("motion", "flat", v, maneuver="brake")
            add("motion", "flat", v)
            for yaw in (-.6, .6):
                add("motion", "flat", v, yaw=yaw, maneuver="slalom" if hard else "turn")

        for v, grade, kind in itertools.product((.8, 1.6), (16, 18, 20) if hard else (4, 8, 12),
                                                ("uphill", "downhill")):
            add("slope", kind, v, grade=grade)
        for mm, length, v in itertools.product((40, 50) if hard else (10, 20, 30),
                                               (1., 2.), (.8, 1.2, 1.8) if hard else (.8, 1.6)):
            add("wave", "wave", v, mm=mm, length=length)

        # Select speed and profile together, then apply exactly the same three wheel paths.
        steps = ([(20, 1.2, False), (25, .8, True), (15, 2., True), (10, 3., False)] if hard else
                 [(5, 2., False), (10, .6, True), (10, 1.2, False), (15, 1.2, True)])
        grooves = ([(25, 2., .22, True), (30, .8, .4, False), (30, 1.6, .22, False),
                    (40, 1.2, .22, True)] if hard else
                   [(5, 2., .10, False), (10, .6, .22, True), (10, 1.2, .4, False),
                    (20, 1.2, .22, True)])
        pits = ([(40, .6, .24), (40, 1.2, .4), (40, 1.6, .24), (40, 2., .4)] if hard else
                [(10, 2., .24), (20, .6, .4), (20, 1.2, .24), (30, 1.2, .4)])
        for side in SIDES:
            for mm, v, sharp in steps:
                add("step", "step", v, mm=mm, side=side, sharp=sharp)
            for mm, v, length, sharp in grooves:
                add("groove", "groove", v, mm=mm, length=length, side=side, sharp=sharp)
            for mm, v, length in pits:
                add("pit", "pit", v, mm=mm, length=length, side=side)

        for v, mm, length in itertools.product((1.2, 1.6, 2.) if hard else (1., 1.6),
                                               (18, 20) if hard else (5, 10, 15), (4., 6.)):
            add("rough", "rough", v, mm=mm, length=length)
        for g, mm in itertools.product((4, 8, 12, 16), (5, 10, 15, 20)):
            if hard == (g == 16 or mm == 20):
                add("route", "route", 1.2, grade=g, mm=mm, length=6.)
        other = ([(.8, 16, 15), (1.6, 12, 20), (1.6, 16, 10), (2., 8, 15), (2., 12, 10)] if hard
                 else [(.8, 4, 10), (1., 8, 10), (1.6, 8, 5)])
        for v, grade, mm in other:
            add("route", "route", v, grade=grade, mm=mm, length=4. if v < 1 else 6.)

        for value, axis, sign in itertools.product((3., 4., 5.) if hard else (.25, 1., 2.),
                                                   ("x", "y"), (-1, 1)):
            add("push", "flat", 1.2, challenge={f"push_{axis}_Ns": value * sign})

        # Isolate one perturbation at a time on the same three carrier tasks.
        for kind, opts in (("flat", dict(yaw=.6)), ("uphill", dict(grade=8)), ("rough", dict(mm=10))):
            for kg in ((2.5, 3., 3.5, 4.) if hard else (.25, .5, 1., 2.)):
                add("payload", kind, 1.2, challenge=dict(payload_kg=kg), **opts)
            for wheel, ball in ([(.2, None), (.35, None), (None, .2), (None, .35)] if hard else
                                [(.5, None), (1.2, None), (None, .5), (None, 1.2)]):
                effect = dict(wheel_mu=wheel) if wheel else dict(ball_mu=ball)
                add("grip", kind, 1.2, challenge=effect, **opts)
            for effect in (dict(latency_ms=15 if hard else 8), dict(lag_ms=4 if hard else 1),
                           dict(drop=.10 if hard else .03), dict(jitter_us=4000 if hard else 1500)):
                add("delay", kind, 1.2, seed=981001 if hard else 981000, **effect, **opts)

        # Public, reproducible combinations. Not a blind validation sample.
        for i, kind in enumerate(("step", "groove", "pit", "uphill", "downhill", "route") * 2):
            seed = (982100 if hard else 982000) + i
            rng = random.Random(seed)
            speed = round(rng.uniform(1., 1.8) if hard else rng.uniform(.9, 1.5), 3)
            opts = dict(seed=seed, height=rng.choice([670, 780, 930, 1030]),
                        mode="linear_density" if i % 2 else "fixed_mass",
                        start=round(speed * rng.uniform(1.7, 2.25), 4),
                        drop=.06 if hard else .02, jitter_us=rng.randint(500, 3000),
                        lag_ms=2 if hard else .5, latency_ms=rng.randint(5, 12),
                        challenge=dict(payload_kg=round(rng.uniform(.2, 1.5), 3),
                                       wheel_mu=round(rng.uniform(.5, 1.), 3)))
            if kind in ("step", "groove", "pit"):
                opts.update(side="left" if i < 6 else "right", mm=(18, 25, 35)[i%6] if hard else (8, 12, 18)[i%6])
                if kind == "groove":
                    opts["length"] = .22
            else:
                opts["grade"] = 16 if hard else 8
                if kind == "route":
                    opts.update(mm=15 if hard else 10, length=4.)
            add("combined", kind, speed, **opts)

    tier = "boundary"
    for v, direction in itertools.product((.6, 1.2, 2.), ("uphill", "downhill")):
        add("slope", direction, v, grade=25, length=2.4 if v == .6 else 3.6)
    for side in SIDES:
        for sharp in (False, True):
            add("step", "step", 1.2, side=side, mm=30, sharp=sharp)
            add("groove", "groove", 1.2, side=side, mm=50, length=.22, sharp=sharp)
        for length in (.24, .4):
            add("pit", "pit", 1.2, side=side, mm=50, length=length)
    for v, length in itertools.product((1., 1.2, 1.6), (4., 6.)):
        add("rough", "rough", v, mm=30, length=length)
    for axis, force in itertools.product(("x", "y"), (-6., 6.)):
        add("push", "flat", 1.2, challenge={f"push_{axis}_Ns": force})
    for v, kind in itertools.product((1., 1.6), ("flat", "uphill", "rough")):
        add("grip", kind, v, challenge=dict(wheel_mu=.1), **(
            {"yaw": .6} if kind == "flat" else {"grade": 8} if kind == "uphill" else {"mm": 10}))
    return rows


def fingerprint(rows):
    return hashlib.sha256(json.dumps(rows, sort_keys=True, allow_nan=False).encode()).hexdigest()
