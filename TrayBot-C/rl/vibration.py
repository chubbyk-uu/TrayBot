"""E2.5-F 用同一组站立观测测局部响应，另在真实闭环中测力矩频谱。"""
import numpy as np

from bc_eval import table, weights
from diagnose_dagger import modes
from e0 import ROOT, STAND
from student import CAPS, CHANNELS, FRAMES, native, sample
from torque_noise import TAPS

NAMES = ("common", "diff", "pitch", "roll")


def history_jacobian(w, x):
    """Mean output derivative in physical units, indexed by tap, output and input."""
    basis = np.array(((1, 1, 0, 0), (-1, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)), "f")
    delta = .002
    h = np.zeros((FRAMES, 4, x.shape[1]), "f")
    for j in range(FRAMES):
        start = j*CHANNELS+26
        h[j, :, start:start+4] = delta*basis/CAPS

    def evaluate(direction):
        obs = (x+direction[:, :, None, :]).reshape(-1, x.shape[1])
        out = modes(native.student_infer(w, obs)*CAPS)
        return out.reshape(FRAMES, 4, len(x), 4)

    return ((evaluate(h)-evaluate(-h))/(2*delta)).mean(2).transpose(0, 2, 1)


def sweep(jacobian):
    # Relative phase of previous torque samples under an ideal 5 ms hold.
    phase = np.exp(-2j*np.pi*np.outer(np.arange(101), TAPS)/200)
    return np.einsum("ft,tij->fij", phase, jacobian)


def band_rms(u, fs):
    """30–100 Hz RMS with Hann window, without double counting the Nyquist bin."""
    win = np.hanning(len(u))
    spectrum = np.fft.rfft((u-u.mean(0))*win[:, None], axis=0)
    power = abs(spectrum)**2 * (2/(len(u)*np.dot(win, win)))
    power[0] *= .5
    if len(u) % 2 == 0:
        power[-1] *= .5
    hz = np.fft.rfftfreq(len(u), 1/fs)
    return np.sqrt(power[(hz >= 30) & (hz <= 100)].sum(0))


def high_band(u, fs=1000):
    return {name+"_hf100": v for name, v in zip(NAMES, band_rms(modes(u), fs), strict=True)}


def reference_states():
    p = weights(ROOT/"reference/rl-e25e/heading-1249001.npz")
    rows, batch, _ = sample([STAND["spec"]], **p, stand=True)
    if rows[0]["end"] != "time":
        raise RuntimeError("缺少固定站立轨迹")
    # Keep both even and odd samples, with 1 ms and 0 ms IMU age.
    return batch[0, 2400::5, :-4].copy()


def response_tables(paths, out, keys=("mode", "seed")):
    x = reference_states()
    rows, detail = [], []
    for mode, seed, path in paths:
        h = history_jacobian(weights(path)["weights"], x)
        tag = {keys[0]: mode, keys[1]: seed}
        response = sweep(h)
        lateral = response[:, 1::2, 1::2]
        eig = np.linalg.eigvals(lateral)
        rho = abs(np.linalg.eigvals(response)).max(1)
        singular = np.linalg.svd(response, compute_uv=False)[:, 0]
        for f, j in enumerate(response):
            detail.append(dict(tag, hz=f, rho=rho[f], singular=singular[f],
                               **dict(zip(NAMES, abs(j.diagonal()), strict=True))))
        j = response[-1].real
        rows.append(dict(tag, **dict(zip(NAMES, j.diagonal(), strict=True)),
                         roll_to_diff=j[1, 3], diff_to_roll=j[3, 1], min_real=eig[-1].real.min(),
                         rho100=rho[-1], max_rho=rho.max(), max_rho_hz=rho.argmax(),
                         max_singular=singular.max(), max_singular_hz=singular.argmax()))
    table(out/"nyquist.tsv", rows)
    table(out/"frequency.tsv", detail)
