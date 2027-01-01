import contextlib
import io
import runpy
import sys

import numpy as np

sys.argv = [
    "x",
    (sys.argv[1] if len(sys.argv) > 1 else "experiments/ballistics/data/dem/Terrain005.asc"),
]
sys.stdout.reconfigure(encoding="utf-8")
with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO())):
    g = runpy.run_path(sys.path[0] + "/slope_plane.py")
load, dem = g["load"], g["dem"]
rows = load(["E4", "E4b"])
di = np.array([r["impact_y"] - dem(r["impact_x"], r["impact_z"]) for r in rows])
do = np.array([r["own_y"] - dem(r["own_x"], r["own_z"]) for r in rows])
print(f"착탄 y - DEM: 평균 {di.mean():+.3f} sd {di.std():.3f} 범위 {di.min():+.2f}~{di.max():+.2f}")
print(f"아군 y - DEM: 평균 {do.mean():+.3f} sd {do.std():.3f}")
for r, d in (
    sorted(zip(rows, di), key=lambda t: t[1])[:4] + sorted(zip(rows, di), key=lambda t: t[1])[-3:]
):
    print(
        f"  {r['exp']} obj={r['obj']} impact ({r['impact_x']:.1f},{r['impact_y']:.2f},{r['impact_z']:.1f}) DEM {dem(r['impact_x'], r['impact_z']):.2f} 차 {d:+.2f}"
    )
