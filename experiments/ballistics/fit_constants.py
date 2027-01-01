"""data/shots.csv -> 궤도 상수 추정 (최소제곱).

관측: 탄착 x·z (m), 체공시간 T = 탄착 보고 벽시계 - 사격 응답 벽시계 (s).
모델: ballistics.trajectory. 저항 형태 none / linear / quad를 각각 맞추고 잔차로 비교한다.
피팅에서 E1의 5발 중 1발(순서상 4, 9, ...)을 빼 검증용으로 둔다.

실행: exp -m experiments.ballistics.fit_constants [--exp E0,E1] [--alpha]
"""

import argparse
import csv
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from experiments.ballistics.ballistics import Constants, trajectory

DATA = Path(__file__).parent / "data"
DEFAULT_BASE = Constants()
SIG_P, SIG_T = 0.02, 0.015  # 위치 (m), 시간 (s, 30 FPS 프레임 반쯤) 가중


def info_by_shot():
    """/info 원본(소수 자릿수 전부)에서 발마다 비행 중 첫 줄: 포신 각도·위치 (/get_action 값은 소수 2자리로 잘림)"""
    out = {}
    for f in sorted(DATA.glob("info_*.csv")):
        for r in csv.DictReader(Path(f).read_text(encoding="utf-8").splitlines()):
            if r["shot_id"] and r["shot_id"] not in out:
                out[r["shot_id"]] = {
                    k: float(r[k])
                    for k in ("x", "y", "z", "tur_x", "tur_y", "body_x", "body_y", "body_z")
                }
    return out


def info_rows():
    rows = []
    for f in sorted(DATA.glob("info_*.csv")):
        for r in csv.DictReader(Path(f).read_text(encoding="utf-8").splitlines()):
            if r["body_y"]:
                rows.append((float(r["wall"]), float(r["body_y"]), float(r["body_z"])))
    rows.sort()
    return rows


def attitude_spread(rows, w0, w1):
    """벽시계 [w0, w1] 사이 /info의 차체 pitch·roll 변화 폭 (°). 차체가 떨리면 발사 순간 자세를 모름"""
    import bisect

    i, j = bisect.bisect_left(rows, (w0,)), bisect.bisect_right(rows, (w1, 1e9, 1e9))
    seg = rows[i:j]
    if len(seg) < 2:
        return 0.0
    d = lambda vals: (
        max((v - vals[0] + 180) % 360 - 180 for v in vals)
        - min((v - vals[0] + 180) % 360 - 180 for v in vals)
    )
    return max(d([r[1] for r in seg]), d([r[2] for r in seg]))


def load(exps, precise=True):
    rows = []
    info = info_by_shot() if precise else {}
    att = info_rows() if precise else []
    for r in csv.DictReader((DATA / "shots.csv").read_text(encoding="utf-8").splitlines()):
        if r["exp"] not in exps or r["impact_object"] in ("NONE", ""):
            continue
        f = {
            k: float(r[k])
            for k in r
            if k not in ("shot_id", "exp", "run", "impact_object", "note", "fire_time")
            and r[k] != ""
        }
        f.update(shot_id=r["shot_id"], exp=r["exp"], obj=r["impact_object"])
        f["T"] = f["impact_wall"] - f["cmd_wall"]
        f["rock"] = attitude_spread(att, f["cmd_wall"] - 1.6, f["cmd_wall"] + 0.6) if att else 0.0
        if (
            r["shot_id"] in info and r["own_speed"] and abs(float(r["own_speed"])) < 0.05
        ):  # 정지 사격만 (움직이면 /info 시점과 다름)
            i = info[r["shot_id"]]
            f.update(
                own_x=i["x"],
                own_y=i["y"],
                own_z=i["z"],
                actual_azimuth=i["tur_x"],
                actual_elevation=i["tur_y"],
            )
        rows.append(f)
    return rows


GROUND = {
    "y": None
}  # None: 발마다 보고된 탄착 높이를 착탄면으로 (보고 점은 궤적 위의 한 물리 스텝 위치라 이게 정확함)


def predict(r, c):
    gy = r["impact_y"] if GROUND["y"] is None else GROUND["y"]
    s = trajectory(
        r["actual_azimuth"], r["actual_elevation"], (r["own_x"], r["own_y"], r["own_z"]),
        (r["own_vx"], r["own_vy"], r["own_vz"]), r["hull_yaw"], r["hull_pitch"], r["hull_roll"], ground_y=gy, c=c,
    )  # fmt: skip
    return s


def residuals(rows, c):
    out = []
    for r in rows:
        s = predict(r, c)
        if s.impact is None:
            out += [1e3, 1e3, 1e3]
            continue
        out += [
            (s.impact[0] - r["impact_x"]) / SIG_P,
            (s.impact[2] - r["impact_z"]) / SIG_P,
            (s.flight_time - r["T"]) / SIG_T,
        ]
    return np.array(out)


BASE = ["v0", "g", "h", "d", "px", "pz", "tau"]
PARAMS = {"none": BASE, "linear": BASE + ["k"], "quad": BASE + ["k"]}
X0 = {
    "v0": 56.0,
    "g": 9.81,
    "h": 2.2,
    "d": 4.0,
    "px": 0.0,
    "pz": 0.3,
    "tau": 0.0,
    "k": 1e-3,
    "alpha": 0.0,
    "lag": 0.03,
}


def fit(rows, names, base=DEFAULT_BASE, sig_scale=None):
    x0 = [getattr(base, n) if n in ("alpha",) else X0[n] for n in names]
    if base.drag == "none" and "k" in names:
        raise ValueError("k without drag")

    def make(x):
        return replace(base, **dict(zip(names, x)))

    sol = least_squares(lambda x: residuals(rows, make(x)), x0, x_scale="jac")
    dof = max(1, len(sol.fun) - len(x0))
    try:
        cov = np.linalg.inv(sol.jac.T @ sol.jac) * (sol.fun**2).sum() / dof
        err = np.sqrt(np.diag(cov))
    except np.linalg.LinAlgError:
        err = np.full(len(x0), np.nan)
    return make(sol.x), dict(zip(names, err)), float(np.sqrt(np.mean(sol.fun**2)))


def report(rows, c, label):
    lines = [
        "| shot | el (°) | 사거리 (m) | 위치 오차 (m) | T 관측 (s) | T 오차 (ms) |",
        "|---|---|---|---|---|---|",
    ]
    perr, terr = [], []
    for r in rows:
        s = predict(r, c)
        R = math.hypot(r["impact_x"] - r["own_x"], r["impact_z"] - r["own_z"])
        e = math.hypot(s.impact[0] - r["impact_x"], s.impact[2] - r["impact_z"])
        dt = (s.flight_time - r["T"]) * 1000
        perr.append(e)
        terr.append(abs(dt))
        lines.append(
            f"| {r['shot_id'][-3:]} {r['exp']} | {r['actual_elevation']:.2f} | {R:.1f} | {e:.3f} | {r['T']:.3f} | {dt:+.0f} |"
        )
    summary = f"{label}: {len(rows)}발, 위치 오차 평균 {np.mean(perr):.3f} m, 최대 {np.max(perr):.3f} m / 시간 오차 평균 {np.mean(terr):.0f} ms, 최대 {np.max(terr):.0f} ms"
    print(f"\n### {summary}")
    print("\n".join(lines))
    return {
        "n": len(rows),
        "pos_mean": float(np.mean(perr)),
        "pos_max": float(np.max(perr)),
        "t_mean_ms": float(np.mean(terr)),
        "t_max_ms": float(np.max(terr)),
    }


def fmt(c, err):
    return "  ".join(f"{n}={getattr(c, n):.5g}±{err[n]:.2g}" for n in err)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--val", default="E4,E5", help="전부 검증용으로 쓸 실험")
    a = ap.parse_args()
    rows = load(["E0", "E1"])
    train = [r for i, r in enumerate(rows) if not (r["exp"] == "E1" and i % 5 == 4)]
    hold = [r for i, r in enumerate(rows) if r["exp"] == "E1" and i % 5 == 4]
    print(f"정지 사격: 피팅 {len(train)}발, 검증 {len(hold)}발")
    out = {"drag": {}}

    # 1) 공기저항 형태: g까지 모두 풀어 비교
    for drag in ("none", "linear", "quad"):
        names = BASE + (["k"] if drag != "none" else [])
        c, err, rms = fit(train, names, Constants(drag=drag))
        out["drag"][drag] = {"const": c.__dict__, "err": err, "rms_norm": rms}
        print(f"[{drag}] rms {rms:.3f}  {fmt(c, err)}")

    # 2) 채택: 저항 없음 + g = 9.81 (Unity 기본값. g를 풀어도 9.68±0.09로 1.4σ 안이고 잔차 차이 없음)
    c, err, rms = fit(train, ["v0", "h", "d", "px", "pz", "tau"], Constants(g=9.81))
    out["chosen"] = {"const": c.__dict__, "err": err, "rms_norm": rms}
    print(f"\n[채택 none, g=9.81] rms {rms:.3f}  {fmt(c, err)}")

    # 3) E3: 속도 상속 alpha와 발사 위치 지연 lag (다른 상수는 고정). 둘 다 고각 5° 한 가지라 함께 풀면
    #    서로 보상해 풀리지 않으므로 하나씩 푼다
    e3 = load(["E3"])
    if e3:
        c0 = replace(c, alpha=0.0, lag=0.0)
        ca, erra, rmsa = fit(e3, ["alpha"], c0)
        cm, errm, rmsm = fit(e3, ["lag"], c0)
        out["E3"] = {
            "alpha": ca.alpha,
            "alpha_err": erra["alpha"],
            "rms_alpha": rmsa,
            "lag": cm.lag,
            "lag_err": errm["lag"],
            "rms_lag": rmsm,
        }
        print(
            f"\n[E3] lag=0, alpha만: alpha={ca.alpha:.4f}±{erra['alpha']:.2g} (rms {rmsa:.2f})  /  alpha=0, lag만: lag={cm.lag:.4f}±{errm['lag']:.2g} s (rms {rmsm:.2f})"
        )
        print(
            f"     alpha=1 (완전 상속)이면 rms {np.sqrt(np.mean(residuals(e3, replace(c0, alpha=1.0)) ** 2)):.1f}"
        )
        out["E3_report_none"] = report(e3, c0, "E3 이동 사격 (alpha=0, lag=0)")
        out["E3_report_lag"] = report(e3, cm, "E3 이동 사격 (alpha=0, lag 적용)")
        c = replace(c, lag=cm.lag)
        out["chosen"]["const"] = c.__dict__

    out["train"] = report(train, c, "피팅 데이터 (E0·E1 80%)")
    out["hold"] = report(hold, c, "검증 데이터 (E1 20%)")
    val = load(a.val.split(","))
    if val:
        out["val"] = report(val, c, f"검증 데이터 ({a.val})")
    (DATA / "fit_result.json").write_text(
        json.dumps(out, indent=1, ensure_ascii=False, default=float), encoding="utf-8"
    )


if __name__ == "__main__":
    main()
