"""2a 冻结底盘。训练和复测均只向托盘网络提供因果观测与当拍轮端增量。"""
import hashlib
from pathlib import Path

import numpy as np

from v76pure_audit import first_attempts, table
from v76pure_course import plan
from v76pure_sample import CHASSIS, FIELDS, Sampler, validate_drive

FROZEN = Path("reference/rl-v76/pure/joint/ema.npy")
SHA = "bf26a871bddc53a131466d5d3e0caa1bbd86fea055ae6f1ff78a2c6f66d7ef2d"


def frozen_chassis(path=FROZEN):
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA:
        raise ValueError("2a requires the unmodified batch 9750 EMA")
    w = np.load(path)
    validate_drive(w)
    assert len(w) == CHASSIS
    w.setflags(write=False)
    return w


def monitor_tray(path, drive, tray, batch, smoke=False):
    """复用独立的首发探针。始终从同一组初态出发，首局结束即停止计数。"""
    details, summary = [], []
    levels = [0., 1.] if batch in (100, 250, 500, 3200) else [1.]
    for level in levels:
        attempts = []
        for b in range(1 if smoke else 5):
            specs = plan("2a", b, level=level, stream=9)
            pool = Sampler(specs)
            chunks = [pool.collect(drive, tray, count=100)[..., -len(FIELDS):].copy() for _ in range(8)]
            attempts.extend(first_attempts(specs, np.concatenate(chunks, axis=1)))
        details.extend(dict(level=level, **r) for r in attempts)
        rim = [r["seconds"] for r in attempts if r["end"] == "rim"]
        summary.append(dict(
            batch=batch, level=level, starts=len(attempts), rim=len(rim),
            first_rim_s=min(rim, default=None), median_rim_s=np.median(rim) if rim else None,
            **{k: sum(r[k] for r in attempts)
               for k in ("reached_2", "reached_6", "reached_11", "reached_16", "turned", "pushed")},
            mean_rms_mm=np.mean([r["rms_mm"] for r in attempts]),
            mean_peak_mm=np.mean([r["peak_mm"] for r in attempts]),
        ))
    table(path / "starts.tsv", details)
    return summary
