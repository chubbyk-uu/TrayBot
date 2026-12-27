"""在单独的新进程中核对从完整经验池恢复后的第一批。只读保存点，不写入训练结果。"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import torch
import v8_course as course
import v8_train as train
from v7 import init
from v76pure_sample import Sampler


def compare(first, other):
    if isinstance(first, torch.Tensor):
        assert torch.equal(first, other)
        assert torch.isfinite(first).all().item()
    elif isinstance(first, dict):
        assert first.keys() == other.keys()
        for k in first:
            compare(first[k], other[k])
    elif isinstance(first, (list, tuple)):
        for a, b in zip(first, other, strict=True):
            compare(a, b)
    else:
        assert first == other


def verify(root):
    init(course.SEED)
    src = root / "resume.pt"
    bank, _, end = course.schedule(train.SHORT + 1)
    specs = course.plan(bank)
    gen = np.random.default_rng(course.SEED)
    states = []
    for graph in (True, False):
        model = train.Uniform(json.loads((root / "config.json").read_text()).get("revised", False))
        model.net.capture = graph
        ema = model.restore(src, gen)
        np.testing.assert_array_equal(ema, np.load(root / "01850/ema.npy"))
        np.testing.assert_array_equal(model.raw, np.load(root / "01850/raw.npy"))
        z = gen.standard_normal((course.LANES, course.HORIZON, 4), dtype="f")
        data = model.collect(Sampler(specs), z, train.SHORT + 1, end)
        assert np.isfinite(data).all()
        if (root / "error.npz").exists():
            with np.load(root / "error.npz") as saved:
                for key, value in (("raw", model.raw), ("ema", ema), ("normal", z), ("rows", data)):
                    np.testing.assert_array_equal(value, saved[key])
        log = model.train(data, train.SHORT + 1, specs)
        assert log["q_steps"] == (train.SHORT + 1 - train.WARM) * train.UPDATES
        assert (model.net.graph is not None) == graph
        assert np.isfinite(list(log.values())).all()
        states.append(
            (
                model.state(),
                torch.cuda.get_rng_state(),
                torch.get_rng_state(),
                gen.bit_generator.state,
                {k: v for k, v in log.items() if not k.endswith("_s")},
                hashlib.sha256(data.tobytes()).hexdigest(),
            )
        )
        del model
    compare(*states)
    print(
        json.dumps(
            dict(
                batch=train.SHORT + 1,
                q_steps=states[0][0]["updates"],
                verified="new CUDA process, physical rows, optimizer, RNG, EMA input, actor, Q, targets and temperature",
                sha256_rows=states[0][-1],
                sha256_raw=hashlib.sha256(np.load(root / "01850/raw.npy").tobytes()).hexdigest(),
                exact=True,
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    verify(cli.parse_args().root)
