"""경사 사격(E4·E4b) 착탄 오차를 세 기준으로 비교.
 A. 3D 최근접 거리 (check_slope.py, 검토 문서 4.3절 기준)
 B. 착탄 높이 평면 수평 오차: 궤적이 impact_y 높이를 지나는 두 점(오르막·내리막) 중 실제 착탄에 가까운 점과의 수평 거리
 C. DEM 교차: 궤적이 지형(Flat And Hills DEM)과 처음 만나는 점과 실제 착탄의 수평 거리 (terrain 착탄만)
실행: (repo root) .venv/Scripts/python.exe experiments/ballistics/slope_plane.py [DEM .asc, 기본 data/dem/Terrain005.asc]
"""

import math
import sys
import types

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
_o = types.ModuleType("scipy.optimize")
_o.least_squares = None
sys.modules.setdefault("scipy", types.ModuleType("scipy"))
sys.modules.setdefault("scipy.optimize", _o)
from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation
from experiments.ballistics.fit_constants import load

Z = np.loadtxt(
    (sys.argv[1] if len(sys.argv) > 1 else "experiments/ballistics/data/dem/Terrain005.asc"),
    skiprows=6,
)[::-1]
CS = 0.5859375


def dem(x, z):
    i, j = z / CS, x / CS
    i0, j0 = int(i), int(j)
    fi, fj = i - i0, j - j0
    return (
        Z[i0, j0] * (1 - fi) * (1 - fj)
        + Z[i0, j0 + 1] * (1 - fi) * fj
        + Z[i0 + 1, j0] * fi * (1 - fj)
        + Z[i0 + 1, j0 + 1] * fi * fj
    )


def launch(r, c=CONST):
    u = barrel_direction(
        r["actual_azimuth"], r["actual_elevation"], r["hull_yaw"], r["hull_pitch"], r["hull_roll"]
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
    return p, c.v0 * u


def pos(p, v, t, g=CONST.g):
    return p + v * t + np.array([0, -0.5 * g * t * t, 0])


def analyse(rows, bias):
    out = []
    for r in rows:
        hit = np.array([r["impact_x"], r["impact_y"], r["impact_z"]])
        p, v = launch(r)
        ts = np.linspace(0, 6, 6001)
        P = p + np.outer(ts, v) + np.outer(0.5 * ts**2, [0, -CONST.g, 0])
        a3d = float(np.min(np.linalg.norm(P - hit, axis=1)))
        # B: impact_y 높이를 지나는 시각 (두 근)
        A, B, C = -0.5 * CONST.g, v[1], p[1] - hit[1]
        disc = B * B - 4 * A * C
        best = None
        if disc >= 0:
            for t in ((-B + math.sqrt(disc)) / (2 * A), (-B - math.sqrt(disc)) / (2 * A)):
                if t > 0:
                    q = pos(p, v, t)
                    d = q[[0, 2]] - hit[[0, 2]]
                    vy = v[1] - CONST.g * t
                    ang = math.degrees(math.atan2(-vy, math.hypot(v[0], v[2])))  # + = 내려오는 중
                    if best is None or np.linalg.norm(d) < np.linalg.norm(best[0]):
                        best = (d, ang, t)
        fwd = v[[0, 2]] / np.linalg.norm(v[[0, 2]])
        side = np.array([fwd[1], -fwd[0]])
        d, ang, _ = best
        # C: DEM 교차 (지형 착탄만)
        cdist = None
        if r["obj"] == "terrain":
            prev = P[0]
            for q in P[1:]:
                if q[1] <= dem(q[0], q[2]) + bias:
                    f0 = prev[1] - dem(prev[0], prev[2]) - bias
                    f1 = q[1] - dem(q[0], q[2]) - bias
                    s = f0 / (f0 - f1) if f0 != f1 else 0.0
                    m = prev + s * (q - prev)
                    cdist = float(np.linalg.norm(m[[0, 2]] - hit[[0, 2]]))
                    cd = m[[0, 2]] - hit[[0, 2]]
                    break
                prev = q
        out.append(
            {
                "exp": r["exp"],
                "rock": r["rock"],
                "obj": r["obj"],
                "a3d": a3d,
                "plane": float(np.linalg.norm(d)),
                "rng": -float(d @ fwd),
                "lat": float(d @ side),
                "ang": ang,
                "dem": cdist,
                "dem_rng": (-float(cd @ fwd) if cdist is not None else None),
                "R": math.hypot(hit[0] - r["own_x"], hit[2] - r["own_z"]),
                "dh": hit[1] - r["own_y"],
            }
        )
    return out


rows = load(["E4", "E4b"])
bias = float(
    np.mean(
        [r["impact_y"] - dem(r["impact_x"], r["impact_z"]) for r in rows if r["obj"] == "terrain"]
    )
)
print(f"DEM 바이어스(착탄 y - DEM 평균, terrain) {bias:+.3f} m")
res = analyse(rows, bias)


def summ(name, sel):
    if not sel:
        return
    a = np.array([s["a3d"] for s in sel])
    b = np.array([s["plane"] for s in sel])
    rg = np.array([s["rng"] for s in sel])
    dm = np.array([s["dem"] for s in sel if s["dem"] is not None])
    print(
        f"| {name} | {len(sel)} | {a.mean():.3f} / {a.max():.3f} | {b.mean():.3f} / {b.max():.3f} | {rg.mean():+.3f} ({rg.min():+.2f}~{rg.max():+.2f}) | "
        + (f"{dm.mean():.3f} / {dm.max():.3f} ({len(dm)}발)" if len(dm) else "—")
        + f" | {(b > 0.6).sum()} |"
    )


print(
    "\n| 묶음 | 발 | A 3D 평균/최대 | B 평면 수평 평균/최대 | B 사거리 방향 평균 (범위) | C DEM 교차 평균/최대 | B > 0.60 m |"
)
print("|---|---|---|---|---|---|---|")
for ex in ("E4", "E4b"):
    allr = [s for s in res if s["exp"] == ex]
    st = [s for s in allr if s["rock"] < 0.05]
    summ(f"{ex} 전체", allr)
    summ(f"{ex} 차체 안정", st)
print("\n착탄 각도별 (E4·E4b 안정, + = 내려오는 중)")
st = [s for s in res if s["rock"] < 0.05]
for lo, hi in ((-90, 0), (0, 5), (5, 10), (10, 90)):
    sel = [s for s in st if lo <= s["ang"] < hi]
    if sel:
        print(
            f"  [{lo}, {hi})°: {len(sel)}발  3D {np.mean([s['a3d'] for s in sel]):.3f}  평면 {np.mean([s['plane'] for s in sel]):.3f} / 최대 {max(s['plane'] for s in sel):.3f}"
        )
print("\n평면 오차 상위 6발")
for s in sorted(res, key=lambda s: -s["plane"])[:6]:
    dm = f"{s['dem']:.2f}" if s["dem"] is not None else "—"
    print(
        f"  {s['exp']} obj={s['obj']} R={s['R']:.0f} m dh={s['dh']:+.1f} 착탄각 {s['ang']:+.1f}° rock={s['rock']:.2f}  3D {s['a3d']:.3f}  평면 {s['plane']:.3f} (사거리 {s['rng']:+.2f}, 옆 {s['lat']:+.2f})  DEM {dm}"
    )
