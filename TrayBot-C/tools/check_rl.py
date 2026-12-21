"""检查训练依赖、GPU 和 D250 零残差轨迹。只用合成数据测试梯度更新。"""
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import pybind11
import torch
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
from torch.utils.cpp_extension import load
from torch.utils.tensorboard import SummaryWriter

ROOT = Path(__file__).resolve().parents[1]


def build_probe(work):
    sdk = Path(os.getenv("MUJOCO_ROOT") or ROOT / ".deps/mujoco-4.2.0").resolve()
    build = work / "native"
    subprocess.run(["cmake", "-S", ROOT, "-B", build, "-G", "Ninja", "-DBUILD_TESTING=OFF",
                    "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_POSITION_INDEPENDENT_CODE=ON",
                    f"-DMUJOCO_ROOT={sdk}"], check=True)
    subprocess.run(["cmake", "--build", build, "--target", "tb_sim", "--parallel"], check=True)
    return load(
        name="traybot_rl_probe", sources=[str(ROOT / "tests/rl_probe.cpp")],
        build_directory=str(work), with_cuda=False,
        extra_include_paths=[pybind11.get_include(), str(ROOT / "include"), str(ROOT / "reference"),
                             str(sdk / "include"), "/usr/include/eigen3"],
        extra_cflags=["-std=c++20", "-DEIGEN_MPL2_ONLY", "-DNDEBUG"],
        extra_ldflags=[str(build / "libtb_sim.a"), str(build / "libtb_core.a"),
                       f"-L{sdk / 'lib'}", f"-Wl,-rpath,{sdk / 'lib'}", "-lmujoco"],
    )


def check_gpu(work):
    if not torch.cuda.is_available():
        raise RuntimeError("PyTorch 无法使用 CUDA")
    print(torch.__version__, torch.cuda.get_device_name(), flush=True)
    torch.manual_seed(42)
    model = torch.nn.Linear(8, 4, device="cuda")
    optimizer = torch.optim.Adam(model.parameters(), lr=0.01)
    x = torch.randn(512, 8, device="cuda")
    losses = []
    for _ in range(5):
        optimizer.zero_grad()
        loss = model(x).square().mean()
        loss.backward()
        optimizer.step()
        losses.append(loss.item())
    if not 0 <= losses[-1] < losses[0]:
        raise RuntimeError(f"GPU 更新异常 {losses}")
    log = str(work / "events")
    with SummaryWriter(log) as writer:
        writer.add_scalar("check/loss", losses[-1], 5)
    events = EventAccumulator(log).Reload().Scalars("check/loss")
    if len(events) != 1 or events[0].step != 5 or events[0].value != losses[-1]:
        raise RuntimeError("TensorBoard 读回值不一致")
    print(f"Adam 更新 5 步，合成数据损失 {losses[0]:.6g} → {losses[-1]:.6g}，TensorBoard 读写通过")


def check_residual(probe):
    batch = torch.zeros((16 * 200, 4), dtype=torch.float64, device="cuda")
    pulse = torch.tensor([0.01, -0.02, 0.03, -0.04], dtype=batch.dtype, device=batch.device)
    for half in (False, True):
        steps, first, _ = probe.compare(str(ROOT), half, batch.cpu().numpy())
        if first is not None:
            raise RuntimeError(f"零残差轨迹首次差异出现在 {first} µs")
        if steps != (32000 if half else 16000):
            raise RuntimeError(f"物理步数异常 {steps}")
        # A zero batch cannot expose ignored or swapped channels.
        test = batch.clone()
        test[1] = pulse
        _, first, change = probe.compare(str(ROOT), half, test.cpu().numpy())
        if first != 5000:
            raise RuntimeError(f"预期 5000 µs 收到残差，实测 {first}")
        np.testing.assert_allclose(change, pulse.cpu().numpy(), rtol=0, atol=1e-12)
        print(f"D250 mpc21 + recovery，步长 {0.5 if half else 1} ms，零残差 {steps} 步一致，"
              "四路残差在 5 ms 按序生效")


if __name__ == "__main__":
    (ROOT / "run").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / "run", prefix="rl-check-") as folder:
        work = Path(folder)
        check_gpu(work)
        check_residual(build_probe(work))
