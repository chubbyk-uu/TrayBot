"""比较独立闭环实发输出，另在候选状态上重算冻结策略请求，隔离轨迹偏移。"""

import numpy as np
from explore_v4 import windows
from student import CAPS, native
from v4 import OBS, baseline


def differences(prefix, delta):
    common = delta[:, :2].mean(axis=1)
    return {
        prefix + "_wheel": np.sqrt(np.mean(delta[:, :2] ** 2)),
        prefix + "_gimbal": np.sqrt(np.mean(delta[:, 2:] ** 2)),
        prefix + "_common": np.sqrt(np.mean(common**2)),
        prefix + "_bias": common.mean(),
    }


class Comparison:
    def __init__(self):
        self.w = baseline()
        self.traces = {}
        self.rows = []

    def __call__(self, tag, c, b, j):
        r = b.rows[j]
        n = round(1000 * r["duration_s"])
        ident = c["id"]
        key = tag["half"], ident
        drive = b.trace[j, :n, 16:20]
        if tag["model"] == "dagger":
            entry = r.get("road", {}).get("entry_s")
            self.traces[key] = drive.copy(), windows(c, entry)
        before, phases = self.traces[key]
        for phase, start, end in phases:
            if end > min(n, len(before)):
                continue
            # Align to the frozen policy's crossing time. Include actions held across boundaries.
            states = np.ascontiguousarray(b.states[j, start // 5 : (end + 4) // 5, :OBS])
            frozen = (native.student_infer(self.w, states) * CAPS).repeat(5, axis=0)
            k = start % 5
            request = b.trace[j, start:end, :4] - frozen[k : k + end - start]
            if tag["model"] == "dagger" and np.max(np.abs(request)) > 2e-5:
                raise ValueError("历史输入或保持时刻错位")
            self.rows.append(
                dict(
                    **tag,
                    id=ident,
                    phase=phase,
                    start_ms=start,
                    end_ms=end,
                    **differences("sent", drive[start:end] - before[start:end]),
                    **differences("same_state", request),
                )
            )
