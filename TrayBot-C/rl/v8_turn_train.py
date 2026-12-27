"""从原 SAC 完整断点恢复。只更新行驶托盘，驻车沿用开发对照的 EMA。"""

import argparse
import time
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8_tray as tr
from v7 import init
from v8_stop import parent, restore, snapshot
from v8_tray_train import record
from v8_turns import TRAIN, approach
from v76pure_sample import TRAY, Sampler, inputs, metrics
from v76tray_joint import plan

START, BUDGET = 1700, 400
REFERENCE = Path("reference/rl-v84/pad/ema-1700.npy")


def course(bank):
    specs = plan(bank, base=TRAIN)
    targets = []
    for group, task, count in (
        ("park", "hold", 4),
        ("script", "straight", 2),
        ("edge", None, 2),
        ("terrain", None, 2),
    ):
        lanes = [
            i
            for i, s in enumerate(specs)
            if s["group"] == group and (task is None or s["task"] == task)
        ]
        assert len(lanes) >= count
        targets.extend(lanes[:count])
    for j, i in enumerate(targets):
        s = specs[i]
        grade = (2, 3, 3, 4, 5)[j // 2]
        # Keep the standard geometry in the mix as well as the randomized designs.
        design = {} if (j + bank) % 3 == 0 else {"height": s["height"], "mode": s["mode"]}
        specs[i] = approach(s["seed"], grade, (-1) ** (j + bank), **design)
    return specs


class Moving(tr.SAC):
    def schedule(self, batch):
        super().schedule(batch)
        if batch > START:
            self.lr[0].fill_(np.interp(batch, [START + 1, START + BUDGET], [1e-5, 5e-6]))

    @torch.no_grad()
    def freeze(self, ema):
        # A graph captured while both heads trained would still step the parking head.
        self.graph = None
        self.eager_remaining = 3
        self.actor.park.requires_grad_(False)
        i = TRAY
        for p in self.actor.park.net.parameters():
            p.copy_(torch.from_numpy(ema[i : i + p.numel()]).view_as(p))
            i += p.numel()
        assert i == ema.size
        np.testing.assert_array_equal(self.actor.park.export(), ema[TRAY:])


def run(checkpoint, out, verify=False):
    init(tr.SEED)
    rng = np.random.default_rng(tr.SEED)
    drive = parent(8050)
    net = Moving()
    replay, ema, d = restore(checkpoint, net, rng, tr.Replay)
    assert d["batch"] in (1500, START) and d["phase"] == "tray" and d["seed"] == tr.SEED
    out.mkdir()
    frozen = np.load(REFERENCE)
    start = time.monotonic()
    limit = 50 if verify else BUDGET
    for batch in range(d["batch"] + 1, START + limit + 1):
        tune = batch > START
        if batch == START + 1:
            np.testing.assert_array_equal(ema, frozen)
            net.freeze(frozen)
            start = time.monotonic()
        if batch % 50 == 1:
            bank = batch // 50
            specs = course(bank) if tune else plan(bank, base=tr.SEED)
            record(out / "course.jsonl", {"batch": batch, "specs": specs})
            env = Sampler(specs)
        noise = rng.standard_normal((48, 128, 4), dtype="f")
        t = time.monotonic()
        rows, extra = sac.sample(
            env, net.actor.native(), noise, tr.bounds(batch), bank_end=batch % 50 == 0, frozen=drive
        )
        x = inputs(rows)
        np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
        if batch % 50 == 1:
            live = metrics(rows)["end"][:, :-1] == 0
            np.testing.assert_array_equal(extra[:, :-1, 4:][live], x["tray"][:, 1:][live])
        data = tr.pack(rows, extra, batch)
        if not np.isfinite(data).all() or np.any(metrics(rows)["end"] == 6):
            raise FloatingPointError(batch)
        sampled = time.monotonic()
        replay.add(data)
        log = net.update(replay, batch, tr.UPDATES, tr.SIZE)
        w = net.actor.native()[0]
        if not np.isfinite(w).all():
            raise FloatingPointError(batch)
        ema += (w - ema) * sac.EMA
        if tune:
            np.testing.assert_array_equal(w[TRAY:], frozen[TRAY:])
            np.testing.assert_array_equal(ema[TRAY:], frozen[TRAY:])
            m = metrics(rows)
            record(
                out / "updates.jsonl",
                dict(
                    batch=batch - START,
                    lr=float(net.lr[0]),
                    sample_s=sampled - t,
                    learn_s=time.monotonic() - sampled,
                    elapsed=time.monotonic() - start,
                    reward=float(data[:, tr.R].mean()),
                    fail=int((m["end"] > 1).sum()),
                    **log,
                ),
            )
            if batch % 50 == 0:
                np.save(out / f"turn-{batch - START:04d}.npy", ema)
    if verify:
        return
    snapshot(
        out / "final.pt",
        net,
        replay,
        ema,
        rng,
        "moving",
        batch,
        seed=tr.SEED,
        elapsed=time.monotonic() - start,
    )
    print("finished", BUDGET, "batches", round(time.monotonic() - start, 1), "s")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("checkpoint", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--verify", action="store_true", help="only reproduce the first checkpoint")
    args = p.parse_args()
    run(args.checkpoint, args.out, args.verify)
