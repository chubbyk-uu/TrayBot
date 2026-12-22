"""E2.5 影子教师对齐与无干预验证，只生成诊断记录。"""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

from bc_data import capture, fields, masks, plan
from bc_eval import table, weights
from e0 import STAND, load_plan, new_run_target, rollout
from student import ROOT, SIZE, native, sample


@dataclass
class Batch:
    rows: list
    states: np.ndarray
    labels: np.ndarray
    schema: dict
    path: np.ndarray
    layout: dict

    def label(self, i):
        return fields(self.labels[i, :self.rows[i]["decisions"]], self.schema)

    def trajectory(self, i):
        return fields(self.path[i, :self.rows[i]["counts"]["physics"]], self.layout)


def collect(cases, w, jobs, *, enabled=True, record=True, stand=False, replay=None, switches=(),
            teacher_masks=()):
    specs = json.dumps([c["spec"] for c in cases], allow_nan=False)
    tape = np.empty(0, dtype=float) if replay is None else np.ascontiguousarray(replay, dtype=float)
    if not np.isfinite(tape).all():
        raise ValueError("无效回放力矩")
    raw, x, y, schema, path, layout = native.student_shadow(
        str(ROOT), specs, w, jobs, enabled, record, stand, tape, switches, teacher_masks)
    batch = Batch(json.loads(raw), x, y, json.loads(schema), path, json.loads(layout))
    for i, r in enumerate(batch.rows):
        if not r["valid"] or r["end"] == "numeric":
            raise RuntimeError(f"无效仿真 {cases[i]['id']}")
        n = r["decisions"]
        if n != (r["ticks"]+4)//5 or not np.isfinite(x[i, :n]).all():
            raise ValueError("学生决策时序异常")
        if enabled:
            f = batch.label(i)
            t = np.arange(n)*5000
            np.testing.assert_array_equal(f["t"], t)
            np.testing.assert_array_equal(f["source"], t//2000*2000)
            solved = f["status"] == 2
            np.testing.assert_array_equal(f["mpc_source"][solved]+10000, t[solved]//10000*10000)
            if not np.isfinite(y[i, :n]).all() or (np.abs(f["limited"]) > [8, 8, 4, 4]).any():
                raise ValueError("教师力矩或诊断值异常")
        if record:
            v = batch.trajectory(i)
            dt = 500 if cases[i]["spec"].get("half") else 1000
            np.testing.assert_array_equal(v["t"], np.arange(r["counts"]["physics"])*dt)
            if enabled:
                stride = 1000//dt
                np.testing.assert_array_equal(f["driver_limited"], v["limited"][::5*stride])
                np.testing.assert_array_equal(f["applied"], v["applied"][::5*stride])
                np.testing.assert_array_equal(f["previous"][1:], v["applied"][4*stride::5*stride][:n-1])
    return batch


def digest(x):
    return hashlib.sha256(np.ascontiguousarray(x).data).hexdigest()


def verify_teacher(cases, jobs):
    # Replay the original plant requests, independently recompute the teacher's decisions.
    rows, x, audit, schema = capture(cases, jobs, 200)
    _, log, cols = rollout(cases, jobs, 200, limited=True)
    b = collect(cases, np.zeros(SIZE, "f"), jobs, replay=log[:, :, cols["request"]])
    result = []
    for i, (c, r) in enumerate(zip(cases, rows, strict=True)):
        n = r["decisions"]
        if b.rows[i]["end"] != r["end"] or n != b.rows[i]["decisions"]:
            raise ValueError(f"教师重放提前结束 {c['id']}")
        np.testing.assert_array_equal(b.states[i, :, :-4], x[i])
        ref = fields(audit[i, :n], schema)
        f = b.label(i)
        for k in ("t", "source", "previous", "request", "limited", "applied", "status", "mpc_source",
                  "submitted", "blend", "degraded", "limited_mode", "guarded", "recovery"):
            np.testing.assert_array_equal(f[k], ref[k], err_msg=f"{c['id']} {k}")
        path = b.trajectory(i)
        for k in ("qpos", "qvel"):
            last = np.searchsorted(path["t"], ref["next_t"])-1
            np.testing.assert_array_equal(path[k][last], ref["next_"+k])
        result.append(dict(id=c["id"], decisions=n, odd=int((f["source"] != f["t"]).sum()),
                           clipped=int(np.any(f["limited"] != f["request"], axis=1).sum()),
                           lagged=int(np.any(f["limited"] != f["applied"], axis=1).sum()),
                           label_sha256=digest(f["limited"])))
    return result


def verify_student(cases, w, jobs, stand=False):
    plain, x, _ = sample([c["spec"] for c in cases], w, 200, jobs=jobs, stand=stand)
    off = collect(cases, w, jobs, enabled=False, stand=stand)
    on = collect(cases, w, jobs, stand=stand)
    if plain != off.rows or plain != on.rows:
        raise RuntimeError("挂载影子教师前后学生评分不同")
    result = []
    for i, (c, r) in enumerate(zip(cases, plain, strict=True)):
        n, steps = r["decisions"], r["counts"]["physics"]
        for run in (off, on):
            np.testing.assert_array_equal(x[i], run.states[i], err_msg=c["id"])
        h = digest(off.path[i, :steps])
        if h != digest(on.path[i, :steps]):
            raise RuntimeError(f"学生轨迹发生变化 {c['id']}")
        f = on.label(i)
        clean, recovery, protected = masks(f)
        result.append(dict(id=c["id"], half=c["spec"].get("half", False), end=r["end"],
                           passed=r["pass"], steps=steps, decisions=n, clean=int(clean.sum()),
                           recovery=int(recovery.sum()), protected=int(protected.sum()),
                           different=int(np.any(f["limited"] != f["driver_limited"], axis=1).sum()),
                           path_sha256=h, label_sha256=digest(f["limited"])))
    return result


def verify(model, out, jobs):
    p = weights(model)
    if p["hz"] != 200 or not p["ema"] or len(p["weights"]) != SIZE:
        raise ValueError("需要 200 Hz 完整历史的 E2 权重")
    w = p["weights"]
    pilots = plan("pilot", 1)
    teacher = verify_teacher(pilots, jobs)
    results = []
    cases = load_plan()
    for half in (False, True):
        roads = [dict(c, spec=dict(c["spec"], half=half)) for c in cases]
        for i in range(0, len(roads), jobs):
            results += verify_student(roads[i:i+jobs], w, jobs)
        results += verify_student([dict(STAND, spec=dict(STAND["spec"], half=half))], w, jobs, True)
    table(out/"teacher.tsv", teacher)
    table(out/"student.tsv", results)
    summary = dict(model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                   teacher={k: sum(r[k] for r in teacher) for k in ("decisions", "odd", "clipped", "lagged")},
                   student={k: sum(r[k] for r in results) for k in
                            ("steps", "decisions", "clean", "recovery", "protected", "different")})
    (out/"checks.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(summary)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--model", type=Path, default=ROOT/"reference/rl-e2/bc200.npz")
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    args.out.mkdir(parents=True)
    verify(args.model, args.out, args.jobs)
