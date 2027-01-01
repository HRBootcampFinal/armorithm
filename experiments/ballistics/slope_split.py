import math
import runpy
import sys

import numpy as np

sys.argv = ["x"]
import contextlib
import io

sys.stdout.reconfigure(encoding="utf-8")
with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO())):
    g = runpy.run_path(sys.path[0] + "/compare_shell.py")
load, closest = g["load"], g["closest"]
rows = load(["E4", "E4b"])
o, j = closest(rows)
sg = lambda a: a - 360 if a > 180 else a
dh = np.array([r["impact_y"] - r["own_y"] for r in rows])
tilt = np.array([math.hypot(sg(r["hull_pitch"]), sg(r["hull_roll"])) for r in rows])
rock = np.array([r["rock"] for r in rows])
R = np.array([math.hypot(r["impact_x"] - r["own_x"], r["impact_z"] - r["own_z"]) for r in rows])


def show(title, key, bins):
    print(f"\n{title}")
    for lo, hi in bins:
        m = (key >= lo) & (key < hi)
        if m.any():
            print(
                f"  [{lo:+g}, {hi:+g}): {m.sum():2d}발  우리 {o[m].mean():.2f} / {o[m].max():.2f}   팀원 {j[m].mean():.2f} / {j[m].max():.2f}"
            )


print(
    f"경사 E4·E4b {len(rows)}발, 고도차 {dh.min():+.1f}~{dh.max():+.1f} m, 차체 기울기 {tilt.min():.1f}~{tilt.max():.1f}°, 사거리 {R.min():.0f}~{R.max():.0f} m"
)
show("고도차(착탄 - 아군, m) 별 평균/최대 오차 (m)", dh, [(-10, -1), (-1, 3), (3, 8), (8, 20)])
show("차체 기울기(°) 별", tilt, [(0, 3), (3, 6), (6, 10), (10, 30)])
st = rock < 0.05
print(
    f"\n차체 안정 {st.sum()}발: 우리 {o[st].mean():.2f} / {o[st].max():.2f}   팀원 {j[st].mean():.2f} / {j[st].max():.2f}"
)
print(
    f"흔들림 {(~st).sum()}발: 우리 {o[~st].mean():.2f} / {o[~st].max():.2f}   팀원 {j[~st].mean():.2f} / {j[~st].max():.2f}"
)
print(
    f"상관(팀원 오차 vs 기울기) {np.corrcoef(j, tilt)[0, 1]:.2f}, (팀원 오차 vs |고도차|) {np.corrcoef(j, abs(dh))[0, 1]:.2f}"
)
