"""리드 사격 24발: 실제 착탄점의 수평 위치에서 예측 궤적의 높이 - 실제 착탄 높이 (= 그 거리에 세운 수직 표적에서의 위아래 빗나감)"""

import csv
import glob
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation

M0 = replace(CONST, v0=56.138, h=2.049, d=4.721, px=0.014, pz=0.348, tau=0.017)
rows = []
for f in sorted(glob.glob("experiments/ballistics/data/leadfire_2027*.csv")):
    if "_tick_" in f or "_info_" in f:
        continue
    rows += [
        r for r in csv.DictReader(Path(f).read_text(encoding="utf-8").splitlines()) if r["impact_x"]
    ]
for name, c in (("기존", CONST), ("M0", M0)):
    vm, ang = [], []
    for r in rows:
        g = lambda k, r=r: float(r[k])
        u = barrel_direction(
            g("act_az"), g("act_el"), g("hull_yaw"), g("hull_pitch"), g("hull_roll")
        )
        p = (
            np.array([g("own_x"), g("own_y"), g("own_z")])
            + hull_rotation(g("hull_yaw"), g("hull_pitch"), g("hull_roll"))
            @ np.array([c.px, c.h, c.pz])
            + c.d * u
        )
        v = c.v0 * u
        hit = np.array([g("impact_x"), g("impact_y"), g("impact_z")])
        vh = math.hypot(v[0], v[2])
        fwd = np.array([v[0], v[2]]) / vh
        s = (hit[[0, 2]] - p[[0, 2]]) @ fwd  # 실제 착탄까지 사거리 방향 수평 거리
        t = s / vh
        y = p[1] + v[1] * t - 0.5 * c.g * t * t
        vm.append(y - hit[1])
        ang.append(math.degrees(math.atan2(c.g * t - v[1], vh)))
    vm = np.array(vm)
    print(
        f"{name}: 수직 표적 위아래 빗나감 평균 {vm.mean():+.3f} m, |최대| {abs(vm).max():.3f} m, 낙하각 {min(ang):.1f}~{max(ang):.1f}°"
    )
