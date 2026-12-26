"""独立复核课程、可复现的断点和关探索抽检，运行目录由调用者指定。"""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
import torch
import v8_course as course
import v8_sac as sac
import v8_train as train
from v7 import init
from v8_screen import check
from v76pure_sample import Sampler


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_checkpoint(out):
    # Use a two-rollout ring to exercise a wrap and real Adam counters in a small file.
    seed = course.SEED + 100000
    init(seed)
    gen = np.random.default_rng(seed)
    with patch.object(train, "SHORT", 10), patch.object(train, "UPDATES", 4):
        policy = train.Uniform()
        policy.replay = sac.Replay(2 * train.STEPS)
        specs = course.plan(0, smoke=True)
        pool = Sampler(specs)
        for batch in (9, 10):
            rows = policy.collect(pool, gen.standard_normal((48, 128, 4), dtype="f"), batch, batch == 10)
            policy.train(rows, batch, specs)
        file = out / "test.pt"
        policy.snapshot(file, policy.raw, gen)

        def advance(u):
            z = gen.standard_normal((48, 128, 4), dtype="f")
            data = u.collect(Sampler(specs), z, 11, False)
            result = u.train(data, 11, specs)
            return data, result, u.state()

        x1, log1, s1 = advance(policy)
        other = train.Uniform()
        other.replay = sac.Replay(2 * train.STEPS)
        other.restore(file, gen)
        x2, log2, s2 = advance(other)
        np.testing.assert_array_equal(x1, x2)
        for k in ("actor", "q", "target"):
            for h, t in s1[k].items():
                assert torch.equal(t, s2[k][h]), (k, h)
        assert torch.equal(s1["log_alpha"], s2["log_alpha"])
        assert log1["q_steps"] == log2["q_steps"] == 12
        file.unlink()
        print("circular replay, optimizer, RNG and graph restart: identical")


def verify(root):
    out = root / "checks"
    out.mkdir()
    for name in ("initial.npy", "course.jsonl"):
        assert digest(root / "sac" / name) == digest(root / "ppo" / name)
        print("paired", name, digest(root / "sac" / name))
    for method in ("ppo", "sac"):
        with (root / method / "updates.tsv").open() as fp:
            data = list(csv.DictReader(fp, delimiter="\t"))
        assert len(data) == 51 and int(data[-1]["steps"]) == 313344
        if method == "ppo":
            print("ratio max", max(float(u["chassis_ratio_error"]) for u in data))
        else:
            print(
                "updates",
                data[-1]["q_steps"],
                "Q absolute peak",
                max(float(u["q_abs_max"]) for u in data if u["q_abs_max"]),
            )
    verify_checkpoint(out)
    # Validate the entire training manifest against native geometry/command constraints.
    hs = hashlib.sha256()
    for bank in range(course.TOTAL // course.BANK):
        specs = course.plan(bank)
        level = course.schedule(bank * course.BANK + 1)[1]
        line = json.dumps(dict(bank=bank, level=level, specs=specs), separators=(",", ":")) + "\n"
        hs.update(line.encode())
        Sampler(specs)
    print("native constructor", course.TOTAL // course.BANK, "banks", hs.hexdigest())
    critic = sac.Twin().cuda()
    critic.load_state_dict(torch.load(root / "sac" / "optimizer.pt", weights_only=True)["q"])
    print(
        "independent monitoring probe",
        check(out / "screen", np.load(root / "sac" / "ema.npy"), 51, critic=critic),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    verify(p.parse_args().root)
