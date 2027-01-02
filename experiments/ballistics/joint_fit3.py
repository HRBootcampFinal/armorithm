"""평지(E0·E1) + 경사(E4) 합동 재피팅, 시간 항 변형 비교. 검증: E4b, E1 검증분, 이동 E3·E3b, 히트박스.
잔차: 궤적 위 최근접점 -> 보고 착탄점 3성분 (check_slope.py와 같은 기준) + 체공시간.
실행 (repo root): scipy가 있는 파이썬으로 `python experiments/ballistics/joint_fit3.py` (scipy는 pyproject의 tank extra: `uv sync --extra tank`)
"""

import sys
from dataclasses import replace

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")
from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation
from experiments.ballistics.fit_constants import load

SIG_P, SIG_T = 0.02, 0.015
TS = np.linspace(0, 4, 4001)


def prep(rows):
    """각 발의 포신 방향·차체 회전은 상수와 무관하니 미리 계산"""
    for r in rows:
        r["_u"] = barrel_direction(
            r["actual_azimuth"],
            r["actual_elevation"],
            r["hull_yaw"],
            r["hull_pitch"],
            r["hull_roll"],
        )
        r["_R"] = hull_rotation(r["hull_yaw"], r["hull_pitch"], r["hull_roll"])
        r["_own"] = np.array([r["own_x"], r["own_y"], r["own_z"]])
        r["_vel"] = np.array([r["own_vx"], r["own_vy"], r["own_vz"]])
        r["_hit"] = np.array([r["impact_x"], r["impact_y"], r["impact_z"]])
    return rows


def shot(r, c, b):
    """진공 포물선 + 수직 속도 편향 b (y += b·t). b = g·dt/2 이면 고정 스텝 적분 어긋남과 같은 꼴"""
    p0 = r["_own"] + r["_vel"] * c.lag + r["_R"] @ np.array([c.px, c.h, c.pz]) + c.d * r["_u"]
    v = c.v0 * r["_u"]
    P = p0 + np.outer(TS, v) + np.outer(TS, [0, b, 0]) + np.outer(0.5 * TS**2, [0, -c.g, 0])
    i = int(np.argmin(((P - r["_hit"]) ** 2).sum(1)))
    # 이웃 세 점으로 포물선 보간해 t 다듬기
    if 0 < i < len(TS) - 1:
        d = ((P[i - 1 : i + 2] - r["_hit"]) ** 2).sum(1)
        den = d[0] - 2 * d[1] + d[2]
        t = TS[i] + (0.5 * (d[0] - d[2]) / den if den > 0 else 0) * (TS[1] - TS[0])
    else:
        t = TS[i]
    pt = p0 + v * t + np.array([0, b * t - 0.5 * c.g * t * t, 0])
    return r["_hit"] - pt, t + c.tau


def plane(r, c):
    p0 = r["_own"] + r["_vel"] * c.lag + r["_R"] @ np.array([c.px, c.h, c.pz]) + c.d * r["_u"]
    v = c.v0 * r["_u"]
    disc = v[1] ** 2 + 2 * c.g * (p0[1] - r["impact_y"])
    t = (v[1] + np.sqrt(max(disc, 0))) / c.g
    q = p0 + v * t
    return np.array([r["impact_x"] - q[0], r["impact_z"] - q[2]]), t + c.tau


def res(rows, c, b):
    out = []
    for r in rows:
        if r.get("_plane"):
            e, t = plane(r, c)
            out += list(e / SIG_P) + ([(t - r["T"]) / SIG_T] if r.get("T") is not None else [])
            continue
        e, t = shot(r, c, b)
        out += list(e / SIG_P) + ([(t - r["T"]) / SIG_T] if r.get("T") is not None else [])
    return np.array(out)


def fit(rows, names):
    x0 = {
        "v0": 56.2,
        "h": 2.15,
        "d": 4.25,
        "px": 0.02,
        "pz": 0.35,
        "tau": 0.01,
        "g": 9.81,
        "b": 0.0,
    }
    names = list(names)

    def make(x):
        kw = dict(zip(names, x))
        b = kw.pop("b", 0.0)
        return replace(CONST, **kw), b

    sol = least_squares(lambda x: res(rows, *make(x)), [x0[n] for n in names], x_scale="jac")
    dof = max(1, len(sol.fun) - len(names))
    cov = np.linalg.pinv(sol.jac.T @ sol.jac) * (sol.fun**2).sum() / dof
    return make(sol.x), dict(zip(names, np.sqrt(np.diag(cov))))


def score(rows, c, b):
    E = np.array([np.linalg.norm(shot(r, c, b)[0]) for r in rows])
    return E.mean(), E.max()


import csv
import glob
from pathlib import Path


def load_lead():
    rows = []
    for f in sorted(glob.glob("experiments/ballistics/data/leadfire_2027*.csv")):
        if "_tick" in f or "_info" in f:
            continue
        for r in csv.DictReader(Path(f).read_text(encoding="utf-8").splitlines()):
            if r["impact_obj"] != "terrain" or not r["impact_x"]:
                continue
            g = {
                k: float(r[k])
                for k in (
                    "own_x",
                    "own_y",
                    "own_z",
                    "hull_yaw",
                    "hull_pitch",
                    "hull_roll",
                    "impact_x",
                    "impact_y",
                    "impact_z",
                )
            }
            g.update(
                actual_azimuth=float(r["act_az"]),
                actual_elevation=float(r["act_el"]),
                own_vx=0.0,
                own_vy=0.0,
                own_vz=0.0,
                T=None,
                rock=0.0,
                exp="LF",
                shot_id=f"{f[-10:-4]}-{r['shot']}",
            )
            rows.append(g)
    return rows


def range_bias(rows, c, b=0.0):
    """평지용: 보고된 impact_y 평면과 궤적의 교차점 -> 수평 오차를 사격 방향(+ = 실제가 더 멀리) 성분으로"""
    out = []
    for r in rows:
        p0 = r["_own"] + r["_vel"] * c.lag + r["_R"] @ np.array([c.px, c.h, c.pz]) + c.d * r["_u"]
        v = c.v0 * r["_u"] + np.array([0, b, 0])
        disc = v[1] ** 2 + 2 * c.g * (p0[1] - r["impact_y"])
        t = (v[1] + np.sqrt(disc)) / c.g
        q = p0 + v * t
        hd = np.array([r["_u"][0], r["_u"][2]])
        hd /= np.linalg.norm(hd)
        out.append(float((np.array([r["impact_x"], r["impact_z"]]) - q[[0, 2]]) @ hd))
    return np.array(out)


flat = prep(load(["E0", "E1"]))
f_train = [r for i, r in enumerate(flat) if not (r["exp"] == "E1" and i % 5 == 4)]
f_hold = [r for i, r in enumerate(flat) if r["exp"] == "E1" and i % 5 == 4]
e4 = [r for r in prep(load(["E4"])) if r["rock"] < 0.05]
e4b = [r for r in prep(load(["E4b"])) if r["rock"] < 0.05]
mov = prep(load(["E3", "E3b"]))
hb = prep(load(["HB", "HB2", "HB3"]))
lead = prep(load_lead())
l_train, l_hold = lead[0::2], lead[1::2]
BASE = ["v0", "h", "d", "px", "pz", "tau"]
print(
    f"리드 {len(lead)}발 -> 피팅 {len(l_train)} / 검증 {len(l_hold)} (번갈아 나눔). 리드 발은 체공시간 잔차 제외(fire_wall 기준 미확인)"
)

M0_C = replace(CONST, v0=56.138, h=2.049, d=4.721, px=0.014, pz=0.348, tau=0.017)
(c_new, b_new), err = fit(f_train + e4 + l_train, BASE)
(c_nl, _), err_nl = fit(f_train + l_train, BASE)  # 대조: 경사 없이 평지+리드만
for r in flat + lead:
    r["_plane"] = True  # 평지·리드: 착탄면 교차 수평 오차 (원래 fit_constants 기준)
(c_p, _), err_p = fit(f_train + e4 + l_train, BASE)
for r in flat + lead:
    r["_plane"] = False
cands = [
    ("기존", CONST, {}),
    ("M0 (평지+E4)", M0_C, {}),
    ("**M3 (평지+E4+리드½)**", c_new, err),
    ("대조: 평지+리드½ (경사 없음)", c_nl, err_nl),
    ("**M4 평지·리드는 착탄면 기준 + E4 최근접**", c_p, err_p),
]

groups = [
    ("평지 검증 7", f_hold),
    ("**리드 검증 12**", l_hold),
    ("**E4b 35**", e4b),
    ("**히트박스 137**", hb),
    ("이동 19", mov),
    ("E4 (피팅)", e4),
    ("리드 피팅 12", l_train),
]
print("\n3D 최근접 거리 평균 / 최대 (m)")
print("| 상수 | " + " | ".join(g for g, _ in groups) + " |\n|" + "---|" * (len(groups) + 1))
for n, c, _ in cands:
    print(
        f"| {n} | "
        + " | ".join("{:.3f} / {:.3f}".format(*score(g, c, 0.0)) for _, g in groups)
        + " |"
    )

print(
    "\n평지 사거리 방향 치우침 (impact_y 평면 교차, + = 실제 착탄이 예측보다 멀다) 평균 (최소~최대) m"
)
fl = [
    ("평지 피팅 36", f_train),
    ("평지 검증 7", f_hold),
    ("리드 피팅 12", l_train),
    ("리드 검증 12", l_hold),
    ("리드 24 전체", lead),
]
print("| 상수 | " + " | ".join(g for g, _ in fl) + " |\n|" + "---|" * (len(fl) + 1))
for n, c, _ in cands:
    cells = []
    for _, g in fl:
        a = range_bias(g, c)
        cells.append(f"{a.mean():+.3f} ({a.min():+.2f}~{a.max():+.2f})")
    print(f"| {n} | " + " | ".join(cells) + " |")

print()
for n, c, e in cands:
    s = lambda k, e=e: f"±{e[k]:.3f}" if k in e else ""
    print(
        f"{n}: v0 {c.v0:.3f}{s('v0')} h {c.h:.3f}{s('h')} d {c.d:.3f}{s('d')} px {c.px:.3f} pz {c.pz:.3f} tau {c.tau:.3f}"
    )
