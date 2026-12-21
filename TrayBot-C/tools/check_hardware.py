"""逐型号对照 Python 质量/惯量/间隙与原生 MuJoCo 装配。"""
import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

from run_paths import new_run_target

ROOT = Path(__file__).resolve().parents[1]


def compare(actual, expected, path="assembly"):
    if isinstance(actual, dict):
        for k, v in actual.items():
            if k != "residual":
                compare(v, expected[k], f"{path}/{k}")
    elif isinstance(actual, list):
        for i, (x, y) in enumerate(zip(actual, expected, strict=True)):
            compare(x, y, f"{path}/{i}")
    elif isinstance(actual, (int, float)):
        if not math.isclose(actual, expected, abs_tol=1e-8, rel_tol=1e-6):
            raise ValueError(f"{path}: {actual} != {expected}")
    elif actual != expected:
        raise ValueError(f"{path}: {actual} != {expected}")


def check(out, name, exe, wheel_nm=None):
    flags = ["--hardware", name]
    if wheel_nm is not None:
        flags += ["--wheel-nm", str(wheel_nm)]
        name = f"{name}-{wheel_nm}"
    for group, args in (("grid", ["--all"]), ("extra", ["--height-mm", "780", "--mode", "linear_density"])):
        path = out / name / group
        subprocess.run([sys.executable, "check_design.py", *flags, *args, "--out", path],
                       cwd=ROOT, check=True)
        for row in json.loads((path / "detail.json").read_bytes()):
            h, mode = int(row["H_mm"]), row["mode"]
            target = path / f"{h}_{mode}"
            subprocess.run([exe, "check", *flags, "--height-mm", str(h), "--mode", mode,
                            "--out", target], cwd=ROOT, check=True)
            meta = json.loads((target / "manifest.json").read_bytes())
            m = json.loads((target / "metrics.json").read_bytes())
            if not m["pass"] or m["clearance"]["pairs"] != row["clearance"]["pairs"]:
                raise ValueError(f"装配或包络数量异常 {target}")
            compare(meta["derived"], row)
            compare(m["clearance"]["bound_mm"], row["clearance"]["continuous_bound"]["between_grid_bound_mm"])
            yield budget(name, row, meta["config"])


def budget(name, row, c):
    g, r, mass = c["g"], c["wheel_radius"], row["loaded_kg"]
    drive = c["wheel_motor"]
    t = drive["continuous"]
    slope = math.radians(30)
    gravity = .5 * mass * g * r * math.sin(slope)
    load = .5 * mass * g * r * math.cos(slope)
    # Upper bounds for quasi-static straight travel, equal wheel loads and no slip.
    capacity = min(t, load * c["sliding_mu"]["wheel_floor"])
    drag = load * c["sizing_only"]["rolling_coefficient"]
    boxes = row["assembly_zero"]["geometry"]
    lower = [boxes[k] for k in ("drive_pack", "axle_case") if k in boxes]

    def clearance(deg):
        a = math.radians(deg)
        return min(1000 * (r + (row["O_z_mm"] / 1000 + b["center_O_m"][2] -
                                   b["size_xyz_m"][2] / 2 - r) * math.cos(a) -
                           b["size_xyz_m"][0] / 2 * math.sin(a)) for b in lower)

    return dict(hardware=name, H=int(row["H_mm"]), mode=row["mode"], mass=mass,
                cg_mm=row["cg_z_mm"], pitch_I=row["J"], mast_mm=row["mast_mm"],
                wheel_I=row["cylinder_y_I"], gap_mm=clearance(0), pitch35_mm=clearance(35),
                pitch45_mm=clearance(45), pairs=row["clearance"]["pairs"],
                bound_mm=row["clearance"]["continuous_bound"]["between_grid_bound_mm"],
                wheel_rpm_3mps=3/r*30/math.pi, knee_W=t*drive["knee_rpm"]*math.pi/30,
                slope30_gravity_Nm=gravity, slope30_sizing_Nm=gravity+drag,
                slope30_spare_Nm=capacity-gravity-drag, slope30_reserve=capacity/(gravity+drag),
                stress_reserve=row["motor"]["wheel"]["stress"]["factor"],
                m1_Nm=row["motor"]["gimbal"]["M1_Nm"], m2_Nm=row["motor"]["gimbal"]["M2_Nm"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--exe", default=ROOT / "build/traybot", type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    if not new_run_target(out):
        parser.error("指定 run 下未使用的目录")
    out.mkdir(parents=True)
    names = ["base", *json.loads((ROOT / "hardware.json").read_bytes())]
    rows = [r for name in names for r in check(out, name, args.exe.resolve())]
    for nm in (6, 7, 8):
        rows.extend(check(out, "d250", args.exe.resolve(), nm))
    with (out / "budgets.csv").open("x", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"装配与离线校核一致 {len(rows)} 组")


if __name__ == "__main__":
    main()
