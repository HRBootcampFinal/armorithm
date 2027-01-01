import contextlib
import io
import runpy
import sys
from dataclasses import replace

import numpy as np

sys.stdout.reconfigure(encoding="utf-8")
with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO())):
    g = runpy.run_path(sys.path[0] + "/compare_shell.py")
from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation

M0 = replace(CONST, v0=56.138, h=2.049, d=4.721, px=0.014, pz=0.348, tau=0.017)
load = g["load"]


def dist(rows, c):
    out = []
    for r in rows:
        hit = np.array([r["impact_x"], r["impact_y"], r["impact_z"]])
        u = barrel_direction(
            r["actual_azimuth"],
            r["actual_elevation"],
            r["hull_yaw"],
            r["hull_pitch"],
            r["hull_roll"],
        )
        own = np.array([r["own_x"], r["own_y"], r["own_z"]])
        vel = np.array([r["own_vx"], r["own_vy"], r["own_vz"]])
        p = (
            own
            + vel * c.lag
            + hull_rotation(r["hull_yaw"], r["hull_pitch"], r["hull_roll"])
            @ np.array([c.px, c.h, c.pz])
            + c.d * u
        )
        ts = np.linspace(0, 6, 6001)
        P = p + np.outer(ts, c.v0 * u) + np.outer(0.5 * ts**2, [0, -c.g, 0])
        out.append(np.min(np.linalg.norm(P - hit, axis=1)))
    return np.array(out)


flat = load(["E0", "E1"])
hold = [r for i, r in enumerate(flat) if r["exp"] == "E1" and i % 5 == 4]
e4b = load(["E4b"])
e4b_st = [r for r in e4b if r["rock"] < 0.05]
for name, rows in [
    ("경사 E4b 전체", e4b),
    ("경사 E4b 안정", e4b_st),
    ("히트박스", load(["HB", "HB2", "HB3"])),
    ("이동 E3·E3b", load(["E3", "E3b"])),
    ("평지 검증", hold),
]:
    a, b = dist(rows, CONST), dist(rows, M0)
    print(
        f"{name} {len(rows)}발: 기존 {a.mean():.3f}/{a.max():.3f} → M0 {b.mean():.3f}/{b.max():.3f}"
    )
