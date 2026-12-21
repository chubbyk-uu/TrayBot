"""V3-C 固定工况筛选。开发、标准路和训练诊断都关闭探索，禁止使用独立测试种子选优。"""
import argparse
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from batch_c import PolicyC, ROOT, Sample, curriculum, scenarios
from evaluate import compare, write_pairs
from ppo_c import reward


def assess(cases, policy, out, jobs, short=False):
    rows, rewards, steady, obstacle, delivered, requested = [], [], [], [], [], []
    tray = []
    for start in range(0, len(cases), jobs):
        chunk = cases[start:start+jobs]
        b = Sample(chunk, policy, jobs=jobs, short=short)
        b.validate()
        rows.extend(b.metrics)
        hz = b.hz
        if short:
            rewards.extend(reward(b, policy.caps if policy else (2., 2., .5, .5)).sum(1).tolist())
        for k, s in enumerate(chunk):
            n = b.metrics[k]["decisions"]
            challenge = s.get("challenge", {})
            if s["kind"] == "flat" and not short and not any(k.startswith("push_") for k in challenge):
                steady.extend(b.delivered2[k, int(4.5*hz):min(n, int(5.8*hz))].mean(axis=1))
            on = b.cost[k, :n, -1] > 0
            obstacle.extend(b.delivered2[k, :n][on].mean(axis=1))
            delivered.extend(b.delivered2[k, :n].mean(axis=1))
            requested.extend((b.delta[k, :n, :2]**2).mean(axis=1))
            tray.extend((b.delta[k, :n, 2:]**2).mean(axis=1))
    out.write_text("".join(json.dumps(m, allow_nan=False)+"\n" for m in rows))
    def rms(x):
        return float(np.sqrt(np.mean(x))) if x else None
    return rows, dict(obstacle=rms(obstacle), steady=rms(steady), delivered=rms(delivered),
                      wheel_request=rms(requested), tray_request=rms(tray),
                      tray_unit="rad" if policy and policy.trim else "Nm",
                      reward=float(np.mean(rewards)) if rewards else None,
                      terminated=sum(m["terminated"] for m in rows))


def main(args):
    out = args.out.resolve()
    if ROOT/"run" not in out.parents or out.exists() or not 1 <= args.jobs <= 128:
        raise ValueError("请使用 run 下的新目录和有效线程数")
    out.mkdir(parents=True)
    splits = dict(dev=scenarios("dev", 81021, 48),
                  routes=[dict(kind="route", speed=1.2, length=6., grade=g, mm=h, seed=0)
                          for g in (4, 8, 12, 16) for h in (5, 10, 15, 20)],
                  probe=curriculum(77533, 0, 48))
    if args.extra_dev:
        splits["dev"].extend(scenarios("dev", 81022, 96))
    policies = {"base": None}
    manifest = {}
    for i, path in enumerate(args.actor):
        name = f"actor-{i}"
        actor = PolicyC.load(path)
        policies[name] = actor
        manifest[name] = dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        if args.ablate:
            policies[name+"-wheels"] = replace(actor, caps=(*actor.caps[:2], 0., 0.))
            policies[name+"-gimbal"] = replace(actor, caps=(0., 0., *actor.caps[2:]))
    (out/"config.json").write_text(json.dumps(dict(actors=manifest, splits=splits), indent=2))
    for split, cases in splits.items():
        for name, policy in policies.items():
            dest = out/f"{name}-{split}"
            rows, stats = assess(cases, policy, dest.with_suffix(".jsonl"), args.jobs, split=="probe")
            if name == "base":
                base = rows
            if split != "probe":
                stats.update(compare(base, rows))
                write_pairs(dest.with_suffix(".tsv"), cases, base, rows)
            if split == "routes":
                # compare() only averages common passes. Include out-of-spec
                # finishes here and never report a truncated route as complete.
                stats["all_routes_rms_mm"] = (None if stats["terminated"] else
                                              float(np.mean([m["ball_rms_mm"] for m in rows])))
            dest.with_suffix(".json").write_text(json.dumps(stats, indent=2, allow_nan=False))
            print(split, name, stats.get("passed"), "early", stats["terminated"], "common RMS",
                  stats.get("ball_rms_mm"), "all routes RMS", stats.get("all_routes_rms_mm"),
                  "delivered", stats["obstacle"], stats["steady"],
                  "return", stats["reward"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--actor", type=Path, nargs="+", required=True)
    parser.add_argument("--ablate", action="store_true")
    parser.add_argument("--extra-dev", action="store_true",
                        help="将 81022 的 96 场追加到 81021，合并统计 144 场开发工况")
    parser.add_argument("--jobs", type=int, default=min(24, os.cpu_count() or 1))
    parser.add_argument("--out", type=Path, required=True)
    main(parser.parse_args())
