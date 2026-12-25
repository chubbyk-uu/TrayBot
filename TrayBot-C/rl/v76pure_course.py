"""独立生成训练工况。生成器不读取考试清单、手柄实录或模型。"""

import math
import random

STAGES = ("1a", "1b", "2a", "2b", "3")
QUOTA = {
    "flat": {"park": 60, "script": 72, "manual": 72, "disturbance": 36},
    "road": {
        "park": 36,
        "script": 24,
        "manual": 24,
        "disturbance": 24,
        "single": 72,
        "combined": 36,
        "arena": 24,
    },
}
QUOTA["road_r"] = dict(QUOTA["road"], script=36, single=60)
DECKS = ("level", "pulse", "follow", "reverse")


def stick(rng, task, v, w, duration):
    """时间单位为 ms，原始手柄命令零阶保持。"""
    commands = [[0, 0, 0]]
    if task == "restart":
        for i in range(3):
            commands += [[4000 + i * 9000, v * (-1) ** i, 0], [7400 + i * 9000, 0, 0]]
    elif task == "arena":
        # First cross a station straight. Stop before reaching the end of the map.
        t = 1000
        for i in range(4):
            commands += [[t, v, 0], [t + 6000, v, w], [t + 6700, v, -w]]
            t += 7400
        commands += [[t, 0, 0], [t + 5000, -v, 0], [t + 10500, 0, 0]]
    else:
        t = 1000
        i = 0
        while t < duration * 1000 - 4500:
            if task == "start":
                speed, yaw = (v * rng.uniform(0.4, 1.0) if i % 2 == 0 else 0.0), 0.0
            elif task == "straight_reverse":
                speed, yaw = v * (-1) ** i, 0.0
            elif task == "mixed":
                speed, yaw = (0.0, 0.0) if i % 5 == 3 else (v * (-1) ** (i // 3), w * (-1) ** i)
            elif task == "random":
                speed, yaw = (rng.uniform(-1, 1) * a for a in (v, w))
            elif task == "circle":
                speed, yaw = v, w
            elif task == "pivot":
                speed, yaw = 0, w * (-1) ** i
            elif task == "reverse":
                speed, yaw = v * (-1) ** i, w * (-1) ** (i // 2)
            else:
                speed, yaw = v, w * (-1) ** i
            commands.append([t, speed, yaw])
            t += rng.randrange(65 if task in ("mixed", "random") else 150, 530) * 10
            i += 1
        commands.append([duration * 1000 - 4000, 0, 0])
    return commands


def terrain(s, group, k, rng, level):
    turn = group == "combined"
    if turn:
        kind = ("uphill", "downhill", "step", "groove", "pit", "wave", "rough", "route")[k % 8]
        s.update(
            task="turn_" + kind, maneuver="turn", yaw=rng.choice([-1, 1]) * rng.uniform(0.35, 0.60)
        )
    else:
        kind = (
            "uphill",
            "downhill",
            "step",
            "groove",
            "pit",
            "wave",
            "rough",
            "flat",
            "step",
            "groove",
            "route",
            "rough",
        )[k % 12]
        s["task"] = "low_grip" if kind == "flat" else kind
    v = rng.uniform(0.8, 1.2 + level * 1.8)
    local = kind in ("step", "groove", "pit")
    if local and rng.random() < 0.6:
        v = rng.uniform(1.1 + 1.4 * level, 1.2 + 1.8 * level)
    if turn:
        v = max(1.05, v)
    # Centre the entrance around the turn, allowing for the acceleration ramp.
    a = 0.8 if v <= 1.2 else 2.0
    start = (
        v * (rng.uniform(4.32, 4.62) - 0.5 * (v / a + a / 2)) if turn else v * rng.uniform(1.6, 2.5)
    )
    s.update(kind=kind, speed=v, start=start)
    if kind in ("uphill", "downhill"):
        s.update(grade=rng.uniform(2, 5 + 11 * level), length=rng.uniform(3, 5))
        if (turn and k // 8 % 2 == 0) or (not turn and k // 12 % 2):
            # The normal driving script ends with a sustained stop here.
            s.update(
                task="slope_stop",
                seconds=40,
                start=v * (3.95 if turn else 6.5),
                length=v * (1.55 if turn else 3.0),
            )
    elif local:
        sharp = kind != "pit" and rng.random() < 0.55
        s.update(
            side=rng.choice(["left", "right", "both"]),
            sharp=sharp,
            length=rng.uniform(0.10, 0.18) if kind == "groove" else rng.uniform(0.20, 0.45),
            mm=rng.uniform(4, 8 + (17 if kind == "step" else 42) * level),
        )
    elif kind == "wave":
        s.update(length=rng.uniform(1.0, 2.0), mm=rng.uniform(5, 10 + 20 * level))
        if turn:
            s.update(push=[0, rng.uniform(-1.5, 1.5) * level], onset_ms=rng.randrange(6400, 7460))
    elif kind in ("rough", "route"):
        s.update(
            length=rng.uniform(4, 6),
            mm=rng.uniform(3, 5 + 10 * level),
            grade=rng.uniform(2.0, 4.0 + 6 * level),
        )
    if kind == "flat" or (kind == "rough" and not turn and k % 12 == 11):
        s["challenge"]["wheel_mu"] = rng.choice([0.1, 0.2, 0.35]) + 0.45 * (1 - level)
    if kind == "route" or rng.random() < 0.25:
        s["challenge"]["payload_kg"] = rng.uniform(0.25, 4.0) * level


def example(stage, group, k, design, seed, level):
    rng = random.Random(seed)
    sign = lambda: rng.choice([-1, 1])
    free = stage[0] != "1"
    # Only the start of free-ball flat training has a new amplitude ramp.
    # From level 0.30 on, retain the original draws and command sequences.
    cold = max(0.0, 1 - level / 0.30) if stage == "2a" else 0.0
    s = {
        "group": group,
        "seed": seed,
        "fixed": not free,
        "height": 630 + 100 * (design // 2),
        "mode": ("fixed_mass", "linear_density")[design % 2],
        "seconds": 16,
        "speed": 0.0,
        "kind": "flat",
        "deck": "learned" if free else rng.choice(DECKS),
        "tilt": rng.uniform(-1, 1) * (0.3 + 1.7 * level),
        "challenge": {},
    }
    if free:
        a = rng.uniform(0, math.tau)
        r = rng.uniform(0, 0.003 + 0.027 * level)
        s.update(offset=[r * math.cos(a), r * math.sin(a)])
        if rng.random() < 0.5:
            s.update(
                lag_ms=rng.uniform(0, 4) * level,
                drop=rng.uniform(0, 0.2) * level,
                latency_ms=5 + rng.uniform(0, 10) * level,
                jitter_us=int(2500 * level),
            )
    if group == "park":
        task = ("hold", "positive", "negative", "restart", "delayed", "early")[k % 6]
        s.update(
            task=task,
            seconds=128 if task == "hold" else 32 if task == "restart" else 16,
            tilt=0.0 if task == "hold" else s["tilt"],
            deck="learned" if free else "level",
        )
        if task == "restart":
            s["knots"] = stick(rng, task, sign() * (0.25 + 0.85 * level), 0, 32)
        elif task != "hold":
            direction = 1 if task == "positive" else -1 if task == "negative" else sign()
            s.update(
                push=[direction * rng.uniform(0.08, 0.16 + 0.44 * level), 0.0],
                onset_ms=rng.randrange(40, 160) if task == "early" else rng.randrange(1800, 5200),
            )
    elif group == "manual":
        task = (
            "circle",
            "eight",
            "pivot",
            "reverse",
            "random",
            "mixed",
            "start",
            "straight_reverse",
        )[k % 8]
        sport = (k // 8 + k) % 2 == 0
        v, w = (1.9, 2.0) if sport else (1.2, 0.6)
        scale = (0.25 + 0.75 * level) * (1.0 if k // 8 % 3 else rng.uniform(0.65, 1.0))
        s.update(task=task, sport=sport, seconds=rng.choice([30, 48, 90, 128]))
        axes = k % 5 in (0, 1)
        s["source"] = "axes" if axes else "command"
        if axes:
            v = w = 1.0
        if cold and sport:
            # At level zero, choose gentle stick throws before generating
            # commands. Device axes still go through mapDevice exactly once.
            if axes:
                w *= 1 - 0.28 * cold  # max throw 0.18, mapped yaw 0.136 rad/s
            else:
                v *= 1 - 0.20 * cold  # max command 0.38 m/s
                w *= 1 - 0.70 * cold  # max command 0.15 rad/s
        s["knots"] = stick(rng, task, sign() * v * scale, sign() * w * scale, s["seconds"])
    elif group == "script" or (group == "disturbance" and not free and stage == "1a"):
        task = ("turn", "slalom", "brake", "straight")[k % 4]
        v = (0.3, 1.2, 3.0, rng.uniform(0.18, 3.3))[(k // 4) % 4]
        if group == "disturbance":
            task, v = "brake", rng.uniform(2.5, 3.2)
            s["deck"] = "reverse" if k % 3 else "pulse"
        elif stage == "1b" and task == "brake" and k // 4 % 3 == 2:
            v = rng.uniform(2.65, 3.15)
            s["deck"] = "reverse"
        elif not free:
            s["deck"] = DECKS[(k // 4 + k // 16) % 4]
        s.update(
            task=task,
            maneuver=task,
            speed=(1 if rng.random() < 0.65 else -1) * min(0.4 + 2.9 * level, v),
            yaw=sign() * 0.6 * (0.25 + 0.75 * level) if task in ("turn", "slalom") else 0.0,
        )
    elif group == "disturbance":
        low, high = 0.25, 0.7 + 3.3 * level
        vmax = 1.2 + 1.8 * level
        if cold:
            low += cold * (0.08 - low)
            high += cold * (0.16 - high)
            vmax += cold * (0.4 - vmax)
        pulse = sign() * rng.uniform(low, high) if k % 6 else 0.0
        speed = rng.uniform(0.3, vmax)
        onset = rng.randrange(3900, 8900)
        if cold and k % 6 in (1, 3):
            # One matched longitudinal push and one lateral push in the
            # first second of acceleration. Leave the other three pushes late.
            early = 2000 + (onset - 3900) // 5
            onset = round(onset + cold * (early - onset))
        s.update(
            task="push" if pulse else "unforced",
            speed=speed,
            push=[pulse, 0.0] if k % 3 else [0.0, pulse],
            onset_ms=onset,
        )
    elif group == "arena":
        order = rng.sample(range(1, 6), 5)
        if order == sorted(order):
            order.reverse()
        s.update(task=group, kind=group, spawn=1 + k % 10, station_order=order, seconds=48)
        s["knots"] = stick(
            rng, group, rng.uniform(0.65, 0.8 + 0.4 * level), sign() * rng.uniform(0.04, 0.24), 48
        )
    else:
        terrain(s, group, k, rng, level)
    if s["deck"] not in ("learned", "level"):
        s.update(
            follow=(0 if s["deck"] == "pulse" else 1 if s["deck"] == "follow" else -1)
            * rng.uniform(0.55, 1.0)
            * (0.25 + 0.75 * level),
            wave=[
                rng.uniform(10.9, 11.4) if s["task"] == "brake" else rng.uniform(2, 7),
                rng.uniform(0.28, 0.6),
                sign() * rng.uniform(0.02, 0.11) * level,
                sign() * rng.uniform(0.02, 0.11) * level,
            ],
        )
    if free and level >= 0.3 and rng.random() < 0.18:
        # Isolated drops usually leave the optical estimate valid. Cover
        # temporary loss of one or both axes after successful acquisition.
        start = rng.randrange(280, 900) if k % 2 else rng.randrange(2100, 6500)
        s["occlusion"] = [start, start + rng.randrange(85, 165), rng.randint(1, 3)]
    return s


def revise(s, i, cycle, level):
    """1b-R. Keep the old 1b generator for exact replay of that experiment."""
    rng = random.Random(s["seed"] + 10_000_000)
    if s["group"] == "script" and i >= 24:
        j = i - 24
        design = (j + 3 * cycle) % 10
        turn = (design + cycle) % 2 == 0
        s.update(height=630 + 100*(design//2), mode=("fixed_mass", "linear_density")[design%2],
                 task="turn" if turn else "straight", maneuver="turn" if turn else "straight",
                 speed=rng.uniform(2.8, 3.2) * (.4 + .6*level),
                 yaw=rng.choice([-1, 1])*rng.uniform(.42, .60) if turn else 0.,
                 deck="level" if j < 10 else "follow", follow=0. if j < 10 else rng.uniform(.55, 1.))
        s.pop("wave", None)
    if "wheel_mu" in s["challenge"]:
        values = [mu + .45*(1-level) for mu in (.10, .20, .30, .35, .45)]
        shift = (i//12 + cycle + (s["kind"] == "rough")) % len(values)
        s["friction"] = values[shift:] + values[:shift]
        s["challenge"]["wheel_mu"] = s["friction"][0]
    if s["group"] == "single" and s["kind"] in ("uphill", "downhill"):
        # Each direction keeps one ordinary and four prolonged stops per cycle.
        if (i//12 + cycle) % 5 < 4:
            s.update(task="slope_stop", seconds=40, start=s["speed"]*rng.uniform(5.8, 6.4),
                     length=s["speed"]*rng.uniform(3.1, 3.25))
        elif s["task"] == "slope_stop":
            s.update(task=s["kind"], seconds=16, start=s["speed"]*rng.uniform(1.6, 2.5),
                     length=rng.uniform(3, 5))


def plan(stage, bank, level=1.0, stream=0, *, revised=False):
    """五组 48 路，共用一个分层周期。stream 0～2 留给重训，9 只做预检。"""
    if stage not in STAGES or not (0 <= bank < 1000 and 0 <= stream <= 9 and 0 <= level <= 1):
        raise ValueError("course parameters")
    cycle, offset = divmod(bank, 5)
    base = 1_600_000_000 + (5 * stream + STAGES.index(stage)) * 1_000_000 + 240 * cycle
    rng = random.Random(base)
    result = []
    n = 0
    periods = {
        "park": 6,
        "script": 4,
        "manual": 8,
        "disturbance": 6,
        "single": 12,
        "combined": 8,
        "arena": 10,
    }
    if revised and stage != "1b":
        raise ValueError("1b-R only")
    quota = "road_r" if revised else "flat" if stage.endswith("a") else "road"
    for group, count in QUOTA[quota].items():
        for i in range(count):
            # Rotate task/design associations, even for short periodic schedules.
            k = (QUOTA["road"][group] if revised else count) * cycle + i
            repeat, variant = divmod(i, periods[group])
            design = (repeat + 3 * variant + 7 * cycle) % 10
            # Reassign the final twelve single-terrain lanes to fast scripts.
            # All other tasks retain their old random streams.
            lane = n
            if revised and 60 <= n < 180:
                lane = 168 + n - 60 if n < 72 else n - 12
            spec = example(stage, group, k, design, base + lane, level)
            if revised:
                revise(spec, i, cycle, level)
            result.append(spec)
            n += 1
    # A matched no-push control differs only by the external force. Reset streams
    # remain independent, as with other workers.
    if stage != "1a":
        for i, row in enumerate(result):
            if row["task"] == "unforced":
                result[i] = dict(
                    result[i + 1],
                    seed=row["seed"],
                    push=[0.0, 0.0],
                    task="unforced",
                    pair=result[i + 1]["seed"],
                )
    rng.shuffle(result)
    return result[offset::5]
