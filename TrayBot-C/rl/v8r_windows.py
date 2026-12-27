"""用两份冻结的 SAC 复算相同课程的 16 步诊断。只做前向，样本不进入经验池。"""

import argparse
from pathlib import Path

import numpy as np
import torch
import v8_course as course
import v8_sac as sac
from v8_archive import save
from v8_bench import prediction
from v8_direction import load
from v76pure_sample import Sampler, metrics


def audit(src, checkpoint):
    net, raw, spread = load(src, checkpoint)
    rng = np.random.default_rng(course.SEED)
    generator = torch.Generator().manual_seed(course.SEED)
    pool = Sampler(course.plan(course.TOTAL // course.BANK - 1))
    shape = (course.LANES, course.HORIZON)
    for i in range(course.BANK):
        noise = rng.standard_normal((*shape, 4), dtype="f")
        rows, extra = sac.sample(pool, (raw, spread), noise, net.b.numpy(), i == course.BANK - 1)
        eps = torch.randn((np.prod(shape), 2), generator=generator)
        stats = prediction(net, rows, extra, eps)
        end = metrics(rows)["end"]
        # 末拍也能正确估值。前 15 拍中首次非零标记为超时的窗口才受旧问题影响。
        w = np.lib.stride_tricks.sliding_window_view(end, 16, axis=1)[..., :15]
        first = np.take_along_axis(w, (w != 0).argmax(axis=-1)[..., None], axis=-1)
        yield {
            "batch": i + 1,
            "windows": first.size,
            "timeouts": int((first == 1).sum()),
            "physical": int((first > 1).sum()),
            **stats,
        }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("src", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--snapshot", type=Path)
    args = p.parse_args()
    stats = list(audit(args.src, args.snapshot))
    save(args.out, stats)
    print(
        sum(x["timeouts"] for x in stats),
        sum(x["windows"] for x in stats),
        {k: float(np.mean([x[k] for x in stats])) for k in ("td90", "gap90", "abs16", "error16")},
    )
