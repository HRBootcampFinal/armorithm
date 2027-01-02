import sys
import types

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
o = types.ModuleType("scipy.optimize")
o.least_squares = None
sys.modules.setdefault("scipy", types.ModuleType("scipy"))
sys.modules.setdefault("scipy.optimize", o)
from experiments.ballistics.fit_constants import load

Z0 = np.loadtxt(
    (sys.argv[1] if len(sys.argv) > 1 else "experiments/ballistics/data/dem/Terrain005.asc"),
    skiprows=6,
)
CS = 0.5859375


def mk(Z):
    def h(x, z):
        i, j = z / CS, x / CS
        i0, j0 = int(i), int(j)
        fi, fj = i - i0, j - j0
        return (
            Z[i0, j0] * (1 - fi) * (1 - fj)
            + Z[i0, j0 + 1] * (1 - fi) * fj
            + Z[i0 + 1, j0] * fi * (1 - fj)
            + Z[i0 + 1, j0 + 1] * fi * fj
        )

    return h


rows = load(["E4", "E4b"])
for name, Z in [
    ("flipud", Z0[::-1]),
    ("raw", Z0),
    ("fliplr", Z0[:, ::-1]),
    ("rot180", Z0[::-1, ::-1]),
    ("T", Z0.T),
    ("T flipud", Z0.T[::-1]),
    ("T fliplr", Z0.T[:, ::-1]),
    ("T rot180", Z0.T[::-1, ::-1]),
]:
    h = mk(Z)
    di = np.array(
        [r["impact_y"] - h(r["impact_x"], r["impact_z"]) for r in rows if r["obj"] == "terrain"]
    )
    do = np.array([r["own_y"] - h(r["own_x"], r["own_z"]) for r in rows])
    print(
        f"{name:9s} 착탄-DEM 평균 {di.mean():+.2f} sd {di.std():.3f} | 아군-DEM 평균 {do.mean():+.2f} sd {do.std():.3f}"
    )
