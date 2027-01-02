import contextlib
import io
import runpy
import sys

import numpy as np

dem_path = sys.argv[1] if len(sys.argv) > 1 else "experiments/ballistics/data/dem/Terrain005.asc"
sys.argv = ["x", dem_path]
sys.stdout.reconfigure(encoding="utf-8")
with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO())):
    g = runpy.run_path(sys.path[0] + "/slope_plane.py")
load, dem, analyse = g["load"], g["dem"], g["analyse"]
rows = load(["E4", "E4b"])
gap = {r["shot_id"]: r["impact_y"] - dem(r["impact_x"], r["impact_z"]) for r in rows}
good = [r for r in rows if r["obj"] == "terrain" and abs(gap[r["shot_id"]]) < 0.3]
bad = [r for r in rows if r["obj"] == "terrain" and abs(gap[r["shot_id"]]) >= 0.3]
print(
    f"terrain 착탄 {len(good) + len(bad)}발 중 DEM과 0.3 m 안으로 맞는 발 {len(good)}, 어긋나는 발 {len(bad)} (비지형 착탄 {len(rows) - len(good) - len(bad)}발)"
)
print("어긋나는 발의 DEM 차:", " ".join(f"{gap[r['shot_id']]:+.1f}" for r in bad))
res = analyse(good, 0.0)
for ex in ("E4", "E4b"):
    sel = [s for s in res if s["exp"] == ex and s["rock"] < 0.05]
    if not sel:
        continue
    a = np.array([s["a3d"] for s in sel])
    c = np.array([s["dem"] for s in sel])
    rg = np.array([s["dem_rng"] for s in sel])
    print(
        f"{ex} 안정 {len(sel)}발: 3D {a.mean():.3f}/{a.max():.3f}  DEM 교차 수평 {c.mean():.3f}/{c.max():.3f}  사거리 방향 평균 {rg.mean():+.3f} ({rg.min():+.2f}~{rg.max():+.2f})  0.60 초과 {(c > 0.6).sum()}"
    )
print("\nDEM 교차 오차 상위 5발")
for s in sorted(res, key=lambda s: -s["dem"])[:5]:
    print(
        f"  {s['exp']} R={s['R']:.0f} dh={s['dh']:+.1f} 착탄각 {s['ang']:+.1f}° rock={s['rock']:.2f}  3D {s['a3d']:.3f}  DEM {s['dem']:.3f} (사거리 {s['dem_rng']:+.2f})"
    )
