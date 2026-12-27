"""独立于实录的驾驶员动作。所有时刻均是指令到达时刻，不能用来预告地形。"""

import math
import random

from drive_course import DESIGNS, limits, tick, traverse

START = 2_110_000_000
MOVES = ("trim", "counter", "sweep", "release")
LANES = ("center", "slope", "cross", "wave", "mixed", "grip", "step", "groove", "pit",
         "ripple", "gravel", "return")


def gesture(rng, sport, side, move, phase, *, center=False, back=False):
    """生成有意图的推杆、停留和回拨。保留直接松杆、停顿、再次给油。"""
    V, W = limits(sport)
    v = V if rng.random() < .8 else V * rng.uniform(.80, .99)
    # A sweep passes through center without pausing. The other turns include a
    # second correction of a different size. Durations are in simulated seconds.
    if move == "trim":
        width, a = rng.uniform(.48, .87), rng.uniform(.09, .23) * W
    elif move == "counter":
        width, a = rng.uniform(.28, .48), rng.uniform(.46, .87) * W
    elif move == "sweep":
        width, a = rng.uniform(.88, 1.32), rng.uniform(.38, .60) * min(W, 1.36)
    elif move == "release":
        width, a = rng.uniform(.38, .58), rng.uniform(.36, .56) * W
    else:
        raise ValueError(move)
    if center:
        k, seconds = traverse(rng, side, sport, 1.)
        intervals = [(t / 1000, v0, w) for t, v0, w in k]
        t0 = intervals[3][0]
        onset = t0 + (7 + phase) / intervals[1][1]
        # Minor and major corrections both on entry and after turning around.
        starts = [onset, intervals[-3][0] + (3 + phase) / intervals[1][1]]
    elif back:
        # Adjacent lanes are four metres apart. Choose a nominal 2 m turn
        # radius, leave the return path entirely to closed loop dynamics.
        q = .5*v
        turn = 1.2 + 11.4/v
        ret = turn + math.pi/q
        stop = ret + 10.5/v
        intervals = [(0, 0, 0), (.4, v, 0), (turn, v, side*q), (ret, v, 0), (stop, 0, 0)]
        seconds = math.ceil(stop) + 5
        starts = [1.2 + (4 + phase) / v, ret + (3 + phase) / v]
    else:
        # Keep throttle through a second station. The grip strip begins at x=-10.
        stop = 1.2 + 20.5/v
        intervals = [(0, 0, 0), (.4, v, 0), (stop, 0, 0)]
        seconds = math.ceil(stop) + 5
        starts = [1.2 + (dist + phase)/v for dist in (3.8, 14.4)]
    # Zero-integral left/right pairs avoid biasing the dataset toward one turn.
    # No feedback from the simulated path, no transforms on the real controller.
    scale = rng.uniform(.62, .96)
    events = [[0, 0., 0.]]
    j = 0
    t = 10
    while t < seconds * 1000:
        now = t / 1000
        while j+1 < len(intervals) and now >= intervals[j+1][0]:
            j += 1
        at, speed, yaw = intervals[j]
        if speed:
            if at == .4:
                speed *= min(1., (now-.4)/.24)
            for n, start in enumerate(starts):
                x = (now-start)/width
                if not -1.2 < x < 4.:
                    continue
                factor = side * (-1)**n
                if move == "release":
                    # Brake before changing direction. Steering remains live.
                    if -.55 < x < 1.35:
                        speed = 0.
                    elif x >= 1.35:
                        speed *= min(1., (x-1.35)/.56)
                if 0 < x < 4:
                    # Piecewise arcs with unequal excursions. A shorter second pair
                    # corrects the first. No white noise or steering stabilizer.
                    wave = math.sin(math.pi*x)
                    yaw += a * factor * wave * (1 if x < 2 else -scale)
                    if move == "counter" and n == 1:
                        speed *= 1. - .43*abs(wave)
            # Outside the main manoeuvre, a continuous small line correction.
            if move == "trim" or (not yaw and now > 1. and (now % 6) < 4.2):
                # Repeated intentional corrections, with a distinct slower return.
                yaw += .065 * W * math.sin(2.5*now)
        pair = [speed, max(-W, min(W, yaw))]
        if pair != events[-1][1:]:
            events.append([t, *pair])
        t += rng.choice((10, 20, 20))  # physical command updates, sampled at 100 Hz
    return events, seconds


def motion_case(seed, lane, sport, move, side, phase, rank, design, fixed):
    rng = random.Random(seed)
    k, seconds = gesture(rng, sport, side, move, phase, center=lane == 0, back=lane == 11)
    # Forward step then back on groove, or the reverse order.
    spawn = (6 if side < 0 else 7) if lane == 11 else lane
    h, m = design
    if spawn == 8:
        rank = 1
    order = [rank, *[j for j in range(1, 6) if j != rank]]
    return dict(seed=seed, kind="arena", group="motion", task=move, lane=LANES[lane],
                spawn=spawn, station_order=order, sport=sport, height=h, mode=m, side=side,
                fixed=fixed, deck="level" if fixed else "learned", speed=0., tilt=0., challenge={},
                seconds=seconds, source="command", knots=k)


def motion_plan(bank, *, fixed):
    if not 0 <= bank < 100000:
        raise ValueError("course range")
    rng = random.Random(START + bank*48)
    designs = DESIGNS*4 + rng.sample(DESIGNS, 8)
    rng.shuffle(designs)
    out = []
    for lane in range(len(LANES)):
        for sport in (False, True):
            for i in range(2):
                move = MOVES[(i*2 + bank%2 + lane) % 4]
                side = (-1)**(i + bank//2 + lane + sport)
                rank = 1 + (lane + i + bank//4) % 3
                out.append(motion_case(START + bank*48 + len(out), lane, sport, move, side,
                                       rng.uniform(-1.8, 1.8), rank, designs.pop(), fixed))
    return out


SERIES = ("repeat_step", "alternate_step", "repeat_pit", "alternate_pit", "bank_flip")
ROLL_START = 2_115_000_000


def roll_case(seed, kind, sport, side, mm, gap, move, fixed, design=(830, "fixed_mass"),
              phase=0., cycles=4, steer=1):
    """同侧连续、交替单轮、两侧同时反向。动作时刻与地形分别指定。"""
    v, w = limits(sport)
    t0 = 1.25 + 4/v + phase
    k = [[0, 0., 0.], [400, v, 0.]]
    if move != "straight":
        # Keep some trajectories on the narrow wheel tracks. Others deliberately
        # turn across them. Report the actual contacts for each attempt.
        span = {"trim": .28, "counter": .36, "brake": .39}[move]
        amplitude = min(w, {"trim": .17, "counter": .58, "brake": .40}[move])
        for i in range(81):
            t = i/20
            speed = 0. if move == "brake" and .2 < t < .8 else v
            wave = math.sin(math.pi*t) * (1. if t < 2 else -1.)
            k.append([tick(t0+span*t), speed, steer*side*amplitude*wave if i < 80 else 0.])
    k.append([tick(1.2+9/v), 0., 0.])
    return dict(kind=kind, seed=seed, group="roll", task=move, sport=sport, height=design[0],
                mode=design[1], fixed=fixed, deck="level" if fixed else "learned",
                speed=0., road_speed=v, tilt=0., source="command", side="left" if side > 0 else "right",
                mm=mm, start=4., cycles=cycles, length=cycles*gap, challenge={}, knots=k,
                seconds=math.ceil(k[-1][0]/1000)+5)


def roll_plan(bank, *, fixed):
    if not 0 <= bank < 100000:
        raise ValueError("course range")
    rng = random.Random(ROLL_START + 48*bank)
    out = []
    for kind in SERIES:
        for sport in (False, True):
            for side in (-1, 1):
                moves = ("trim", "brake", "counter")
                tasks = ["straight", moves[bank % 3]]
                if kind == "bank_flip":
                    tasks.append(moves[(bank+1) % 3])
                for move in tasks:
                    out.append(roll_case(ROLL_START + 48*bank + len(out), kind, sport, side,
                                         rng.randint(5, 15), rng.randrange(34, 76, 2)/100,
                                         move, fixed, rng.choice(DESIGNS), rng.uniform(-.52, .39),
                                         rng.randint(3, 6), rng.choice([-1, 1])))
    for i in range(4):
        out.append(roll_case(ROLL_START + 48*bank + len(out), SERIES[(bank+i)%5], bool(i%2),
                             (-1)**(i//2), rng.randint(5, 15), .44, "brake", fixed,
                             rng.choice(DESIGNS), -.14))
    return out


def training_bank(bank, *, fixed, level=1.):
    """循环使用基础、连续操纵、基础、横滚、连续操纵。原训练不自动换课。"""
    from drive_course import plan
    if not 0 <= bank < 100000:
        raise ValueError("course range")
    cycle, slot = divmod(bank, 5)
    if slot in (0, 2):
        return plan(cycle*2 + slot//2, fixed=fixed, level=level)
    if slot == 3:
        return roll_plan(cycle, fixed=fixed)
    return motion_plan(cycle*2 + (slot == 4), fixed=fixed)
