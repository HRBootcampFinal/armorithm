"""팀원 Shell(lead_shot/aim/ballistics.py, data/ballistics.json) vs 우리 Constants, 같은 shots.csv로 착탄 오차 비교.
실행: (repo root) .venv/Scripts/python.exe <this file>
"""

import math
import sys

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
import types

# fit_constants는 scipy.optimize를 import만 하고, 여기서 쓰는 load/predict는 scipy가 필요 없음
_opt = types.ModuleType("scipy.optimize")
_opt.least_squares = None
sys.modules.setdefault("scipy", types.ModuleType("scipy"))
sys.modules.setdefault("scipy.optimize", _opt)
from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation
from experiments.ballistics.fit_constants import load, predict

# 팀원 ballistics.json (origin/feat/tracking-hit-predictor-jwj, d216898)
JWJ = {
    "v": 57.68254614656685,
    "k": 0.0014741788202809936,
    "muzzle_h": 2.5433940873420537,
    "lag": -0.010367136950297784,
}


def jwj_predict(r, p=JWJ):
    """팀원 식: 서 있는 자리 기준 포구 높이 muzzle_h, 수평 거리 x, dy(x) = muzzle_h + x tanθ - K x²/cos²θ.
    착탄 높이(보고값)를 지나는 내려오는 근으로 x를 구하고, 방위 turret.x 방향으로 놓는다."""
    th, az = math.radians(r["actual_elevation"]), math.radians(r["actual_azimuth"])
    dh = r["impact_y"] - r["own_y"]
    a, b, c = p["k"] / math.cos(th) ** 2, -math.tan(th), dh - p["muzzle_h"]
    disc = b * b - 4 * a * c
    if disc < 0:
        return None, None
    x = (-b + math.sqrt(disc)) / (2 * a)
    pt = (r["own_x"] + x * math.sin(az), r["own_z"] + x * math.cos(az))
    t = x / (p["v"] * math.cos(th)) + p["lag"]
    return pt, t


def errs(rows):
    out = {"ours": [], "jwj": [], "ours_t": [], "jwj_t": [], "R": []}
    for r in rows:
        s = predict(r, CONST)
        out["ours"].append(math.hypot(s.impact[0] - r["impact_x"], s.impact[2] - r["impact_z"]))
        out["ours_t"].append(abs(s.flight_time - r["T"]) * 1000)
        pt, t = jwj_predict(r)
        out["jwj"].append(
            math.hypot(pt[0] - r["impact_x"], pt[1] - r["impact_z"]) if pt else math.nan
        )
        out["jwj_t"].append(abs(t - r["T"]) * 1000 if t else math.nan)
        out["R"].append(math.hypot(r["impact_x"] - r["own_x"], r["impact_z"] - r["own_z"]))
    return {k: np.array(v) for k, v in out.items()}


def fit_jwj(rows, from_muzzle=False, g=9.81):
    """팀원 fit()과 같은 선형 최소제곱 (dy - x tanθ = h0 - K x²/cos²θ). from_muzzle=True면 x, dy를 우리 포구 위치 기준으로."""
    X, TH, DY = [], [], []
    for r in rows:
        th = math.radians(r["actual_elevation"])
        if from_muzzle:
            u = barrel_direction(
                r["actual_azimuth"],
                r["actual_elevation"],
                r["hull_yaw"],
                r["hull_pitch"],
                r["hull_roll"],
            )
            m = (
                np.array([r["own_x"], r["own_y"], r["own_z"]])
                + hull_rotation(r["hull_yaw"], r["hull_pitch"], r["hull_roll"])
                @ np.array([CONST.px, CONST.h, CONST.pz])
                + CONST.d * u
            )
            x, dy = math.hypot(r["impact_x"] - m[0], r["impact_z"] - m[2]), r["impact_y"] - m[1]
        else:
            x, dy = (
                math.hypot(r["impact_x"] - r["own_x"], r["impact_z"] - r["own_z"]),
                r["impact_y"] - r["own_y"],
            )
        X.append(x), TH.append(th), DY.append(dy)
    X, TH, DY = map(np.array, (X, TH, DY))
    A = np.c_[np.ones_like(X), -X * X / np.cos(TH) ** 2]
    (h0, k), *_ = np.linalg.lstsq(A, DY - X * np.tan(TH), rcond=None)
    res = DY - (h0 + X * np.tan(TH) - k * X * X / np.cos(TH) ** 2)
    return h0, k, math.sqrt(g / (2 * k)), float(np.sqrt(np.mean(res**2)))


def closest(rows):
    """check_slope.py 방식: 궤적 위에서 보고된 탄착점(3D)에 가장 가까운 점까지 거리. 오르막·차체에 올라가는 중 맞은 발도 잴 수 있음"""
    o, j = [], []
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
        p = (
            own
            + own * 0
            + np.array(r.get("own_vx", 0) and [r["own_vx"], r["own_vy"], r["own_vz"]] or [0, 0, 0])
            * CONST.lag
        )
        p = (
            p
            + hull_rotation(r["hull_yaw"], r["hull_pitch"], r["hull_roll"])
            @ np.array([CONST.px, CONST.h, CONST.pz])
            + CONST.d * u
        )
        ts = np.linspace(0, 6, 6001)
        P = p + np.outer(ts, CONST.v0 * u) + np.outer(0.5 * ts**2, [0, -CONST.g, 0])
        o.append(float(np.min(np.linalg.norm(P - hit, axis=1))))
        th, az = math.radians(r["actual_elevation"]), math.radians(r["actual_azimuth"])
        xs = np.linspace(0, 300, 30001)
        Q = np.c_[
            own[0] + xs * math.sin(az),
            own[1] + JWJ["muzzle_h"] + xs * math.tan(th) - JWJ["k"] * xs**2 / math.cos(th) ** 2,
            own[2] + xs * math.cos(az),
        ]
        j.append(float(np.min(np.linalg.norm(Q - hit, axis=1))))
    return np.array(o), np.array(j)


def line(name, e):
    j, o = e["jwj"], e["ours"]
    ok = ~np.isnan(j)
    return (
        f"| {name} | {len(o)} | {e['R'].min():.0f}–{e['R'].max():.0f} | {o.mean():.3f} / {o.max():.3f} | "
        f"{np.nanmean(j):.3f} / {np.nanmax(j):.3f} | {np.nanmean(e['ours_t']):.0f} | {np.nanmean(e['jwj_t']):.0f} | {(~ok).sum()} |"
    )


rows_flat = load(["E0", "E1"])
train = [r for i, r in enumerate(rows_flat) if not (r["exp"] == "E1" and i % 5 == 4)]
hold = [r for i, r in enumerate(rows_flat) if r["exp"] == "E1" and i % 5 == 4]
groups = [
    ("평지 정지 E0·E1 (피팅분)", train),
    ("평지 정지 E1 (검증 20%)", hold),
    ("이동 E3·E3b", load(["E3", "E3b"])),
    ("경사 E4·E4b", load(["E4", "E4b"])),
    ("히트박스 HB·HB2·HB3", load(["HB", "HB2", "HB3"])),
]

print(
    "| 묶음 | 발 | 사거리 m | 우리 평균/최대 m | 팀원 평균/최대 m | 우리 시간오차 ms | 팀원 시간오차 ms | 팀원 해 없음 |"
)
print("|---|---|---|---|---|---|---|---|")
for name, rows in groups[
    :3
]:  # 평면 기준은 내려오며 땅에 떨어지는 평지·이동만. 경사·히트박스는 아래 3D 표
    print(line(name, errs(rows)))

# 평지 정지: 거리 구간별
e = errs(rows_flat)
print("\n평지 정지 E0·E1 거리 구간별 (우리 / 팀원 평균 오차 m)")
for lo, hi in [(0, 60), (60, 90), (90, 120), (120, 200)]:
    m = (e["R"] >= lo) & (e["R"] < hi)
    if m.any():
        print(
            f"  {lo}–{hi} m: {m.sum()}발  우리 {e['ours'][m].mean():.3f}  팀원 {np.nanmean(e['jwj'][m]):.3f}"
        )

print(
    "\n가설: 초속 차이는 포구 앞쪽 오프셋을 빼서 생긴다 (팀원 fit()을 우리 평지 데이터에 그대로 적용)"
)
for fm in (False, True):
    h0, k, v, rms = fit_jwj(train, from_muzzle=fm)
    print(
        f"  x 기준 {'포구(우리 기하)' if fm else '서 있는 자리(팀원 방식)'}: h0 {h0:.3f} m, K {k:.6f}, v {v:.2f} m/s, 높이 잔차 rms {rms:.3f} m"
    )
print(f"  참고: 팀원 json v {JWJ['v']:.2f}, 우리 v0 {CONST.v0:.2f}")

print("\n궤적-착탄점 최근접 거리 (check_slope.py 방식, 3D): 우리 평균/최대 | 팀원 평균/최대 (m)")
for name, rows in groups:
    o, j = closest(rows)
    print(
        f"  {name}: {len(rows)}발  우리 {o.mean():.3f} / {o.max():.3f}  |  팀원 {j.mean():.3f} / {j.max():.3f}"
    )
