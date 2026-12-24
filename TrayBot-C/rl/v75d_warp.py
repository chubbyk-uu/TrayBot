"""用同份原生记录测试 GPU 接触与短时轨迹。独立的 MuJoCo Warp 环境运行。"""

import csv
import sys
import time
from pathlib import Path

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp


def test(root, kind, worlds):
    folder = root / kind
    m = mj.MjModel.from_xml_path(str(folder / "model.xml"))
    with (folder / "replay.bin").open("rb") as f:
        assert f.read(8) == b"TBV1REP1"
        frames = np.fromfile(f, np.float64).reshape(-1, 71)
    assert (m.nq, m.nv, m.nu) == (18, 16, 4) and m.opt.timestep == 0.001
    # Sample independent states on both sides of the obstacle. Restore the
    # exact recorded torques for the following 20 ms on both backends.
    idx = np.linspace(2500, min(9000, len(frames) - 21), worlds, dtype=int)
    initial = frames[idx]
    actions = frames[idx[None, :] + np.arange(1, 21)[:, None], 35:39]
    model = mw.put_model(m)
    data = mw.make_data(m, nworld=worlds, nconmax=48, njmax=160)
    assert data.qpos.device.is_cuda

    def reset():
        data.qpos.assign(np.ascontiguousarray(initial[:, 1:19], dtype=np.float32))
        data.qvel.assign(np.ascontiguousarray(initial[:, 19:35], dtype=np.float32))
        data.qacc_warmstart.zero_()

    controls = wp.array(
        np.ascontiguousarray(actions, dtype=np.float32), dtype=wp.float32
    )
    reset()
    mw.step(model, data)
    wp.synchronize()
    with wp.ScopedCapture() as cap:
        mw.step(model, data)

    def run():
        for i in range(20):
            wp.copy(data.ctrl, controls[i])
            wp.capture_launch(cap.graph)

    reset()
    run()
    wp.synchronize()
    t = time.monotonic()
    for _ in range(8):
        reset()
        run()
    wp.synchronize()
    seconds = time.monotonic() - t
    reset()
    wp.copy(data.ctrl, controls[0])
    wp.capture_launch(cap.graph)
    v = data.qvel.numpy().copy()
    nf = data.nefc.numpy().copy()
    for i in range(1, 20):
        wp.copy(data.ctrl, controls[i])
        wp.capture_launch(cap.graph)
    pq = data.qpos.numpy().copy()
    final = data.qvel.numpy().copy()
    if not (
        np.isfinite(final).all() and np.isfinite(pq).all() and np.isfinite(v).all()
    ):
        raise ValueError("nonfinite Warp state")
    d = mj.MjData(m)
    q1 = np.empty_like(v, dtype=float)
    q20 = np.empty_like(final, dtype=float)
    pos = np.empty_like(pq, dtype=float)
    cpu_nf = np.empty_like(nf)
    for j, state in enumerate(initial):
        mj.mj_resetData(m, d)
        d.qpos[:] = state[1:19]
        d.qvel[:] = state[19:35]
        for i in range(20):
            d.ctrl[:] = actions[i, j]
            mj.mj_step(m, d)
            if i == 0:
                q1[j] = d.qvel
                cpu_nf[j] = d.nefc
        pos[j] = d.qpos
        q20[j] = d.qvel
    return {
        "surface": kind,
        "worlds": worlds,
        "physics_per_s": worlds * 160 / seconds,
        "chunks20_per_s": worlds * 8 / seconds,
        "constraint_mismatch": int((cpu_nf != nf).sum()),
        "wheel_rate_1ms_p99": np.quantile(abs(q1[:, 6:8] - v[:, 6:8]), 0.99),
        "wheel_rate_20ms_p99": np.quantile(abs(q20[:, 6:8] - final[:, 6:8]), 0.99),
        "ball_world_20ms_max_mm": np.linalg.norm(
            pq[:, 11:14] - pos[:, 11:14], axis=1
        ).max()
        * 1000,
        "cpu_vs_record_max_qvel": abs(q20 - frames[idx + 20, 19:35]).max(),
    }


def main(root, out):
    wp.init()
    wp.set_device("cuda:0")
    with out.open("x") as f:
        writer = None
        for n in (24, 256, 1024, 4096):
            for kind in ("flat", "groove", "rough", "route"):
                row = test(root, kind, n)
                if not writer:
                    writer = csv.DictWriter(
                        f, fieldnames=list(row), delimiter="\t", lineterminator="\n"
                    )
                    writer.writeheader()
                writer.writerow(row)
                f.flush()


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:]))
