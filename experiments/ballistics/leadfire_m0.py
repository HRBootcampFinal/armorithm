import csv
import glob
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
from experiments.ballistics.ballistics import CONST, trajectory

M0 = replace(CONST, v0=56.138, h=2.049, d=4.721, px=0.014, pz=0.348, tau=0.017)
M3 = replace(CONST, v0=56.095, h=2.047, d=4.814, tau=0.018)
M4 = replace(CONST, v0=56.186, h=2.135, d=4.347, px=0.016, pz=0.356, tau=0.011)
rows = []
for f in sorted(glob.glob("experiments/ballistics/data/leadfire_2027*.csv")):
    if "_tick_" in f or "_info_" in f:
        continue
    for r in csv.DictReader(Path(f).read_text(encoding="utf-8").splitlines()):
        if r["impact_x"]:
            rows.append(
                {
                    k: (float(v) if k not in ("kind", "impact_obj", "note") and v else v)
                    for k, v in r.items()
                }
            )
print(len(rows), "발, 사거리", end=" ")
R = [math.hypot(r["impact_x"] - r["own_x"], r["impact_z"] - r["own_z"]) for r in rows]
print(f"{min(R):.0f}–{max(R):.0f} m")
for name, c in (("기존", CONST), ("M0", M0), ("M3", M3), ("M4", M4)):
    e, rng, lat, dt = [], [], [], []
    for r in rows:
        s = trajectory(
            r["act_az"],
            r["act_el"],
            (r["own_x"], r["own_y"], r["own_z"]),
            (0, 0, 0),
            r["hull_yaw"],
            r["hull_pitch"],
            r["hull_roll"],
            ground_y=r["impact_y"],
            c=c,
        )
        d = np.array([r["impact_x"] - s.impact[0], r["impact_z"] - s.impact[2]])
        az = math.radians(r["act_az"])
        fwd = np.array([math.sin(az), math.cos(az)])
        side = np.array([fwd[1], -fwd[0]])
        e.append(np.linalg.norm(d))
        rng.append(d @ fwd)
        lat.append(d @ side)
        dt.append((r["impact_wall"] - r["fire_wall"]) - s.flight_time)
    e, rng, lat, dt = map(np.array, (e, rng, lat, dt))
    print(
        f"{name}: 지면 착탄 차 평균 {e.mean():.3f} / 최대 {e.max():.3f} m | 사거리 방향 평균 {rng.mean():+.3f} (범위 {rng.min():+.2f}~{rng.max():+.2f}) | 옆 최대 {abs(lat).max():.3f} | 시간차 평균 {dt.mean() * 1000:+.0f} ms"
    )
