"""E4 경사지: 포신 각도·포탑 회전축의 좌표 변환 가설 비교.

가설
  A: playerTurretX/Y는 월드 기준 방위·고각, 회전축 오프셋 (px, h, pz)은 차체 방위로만 돌림
  B: A와 같지만 오프셋을 차체 자세 전체 (yaw -> pitch -> roll)로 돌림
  C: playerTurretX/Y가 차체 기준 -> 차체 자세로 돌려 월드 방향을 만듦 (오프셋도 차체 자세로)
  D: playerTurretX = 포탑 몸체(차체와 함께 기욺)의 월드 방위, playerTurretY = 포신의 월드 고각 (오프셋은 B처럼)
playerBodyX = yaw, playerBodyY = pitch (오르막에서 음수 = 기수 들림), playerBodyZ = roll (Unity 오일러, 도)

오차: 보고된 탄착점과 궤적 사이 최단 거리 (3D). 평지에서 쓴 '착탄면 교차' 대신 이걸 쓰는 이유는 경사지에선
    포탄이 올라가는 중에 언덕에 맞기도 해서다.
실행: exp -m experiments.ballistics.check_slope
"""

import json
import math

import numpy as np

from experiments.ballistics.ballistics import Constants, barrel_direction
from experiments.ballistics.fit_constants import DATA, load


def rot(yaw, pitch, roll):
    """Unity 오일러 (Z -> X -> Y 순으로 적용, 즉 R = Ry(yaw) Rx(pitch) Rz(roll)). 축: x 오른쪽, y 위, z 앞"""
    y, p, r = map(math.radians, (yaw, pitch, roll))
    Ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(p), -math.sin(p)], [0, math.sin(p), math.cos(p)]])
    Rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return Ry @ Rx @ Rz


def local_dir(az, el):
    a, e = math.radians(az), math.radians(el)
    return np.array([math.sin(a) * math.cos(e), math.sin(e), math.cos(a) * math.cos(e)])


def shoot(p, v, g, hit):
    """지형을 모르므로: 궤적에서 보고된 탄착점에 가장 가까운 점 (오르막에 맞으면 올라가는 구간일 수 있음)"""
    ts = np.linspace(0, 6, 6001)
    P = p + np.outer(ts, v) + np.outer(0.5 * ts**2, [0, -g, 0])
    i = int(np.argmin(np.linalg.norm(P - hit, axis=1)))
    return P[i], ts[i]


def predict(r, c, hyp):
    yaw, pitch, roll = r["hull_yaw"], r["hull_pitch"], r["hull_roll"]
    R = rot(yaw, pitch, roll)
    off = np.array([c.px, c.h, c.pz])
    if hyp == "A":
        u = local_dir(r["actual_azimuth"], r["actual_elevation"])
        piv = rot(yaw, 0, 0) @ off
    elif hyp == "B":
        u = local_dir(r["actual_azimuth"], r["actual_elevation"])
        piv = R @ off
    elif hyp == "D":
        u = barrel_direction(r["actual_azimuth"], r["actual_elevation"], yaw, pitch, roll)
        piv = R @ off
    else:
        u = R @ local_dir(r["actual_azimuth"] - yaw, r["actual_elevation"])
        piv = R @ off
    p = np.array([r["own_x"], r["own_y"], r["own_z"]]) + piv + c.d * u
    return shoot(p, c.v0 * u, c.g, np.array([r["impact_x"], r["impact_y"], r["impact_z"]]))


def main():
    fit = json.loads((DATA / "fit_result.json").read_text(encoding="utf-8"))
    c = Constants(**{k: v for k, v in fit["chosen"]["const"].items()})
    import sys

    exps = sys.argv[1].split(",") if len(sys.argv) > 1 else ["E4"]
    rows = load(exps)
    print(
        f"{','.join(exps)} {len(rows)}발, 상수: v0={c.v0:.3f} h={c.h:.3f} d={c.d:.3f} px={c.px:.3f} pz={c.pz:.3f}"
    )
    res = {}
    for hyp in "ABCD":
        errs = []
        for r in rows:
            hit, _t = predict(r, c, hyp)
            errs.append(float(np.linalg.norm(hit - [r["impact_x"], r["impact_y"], r["impact_z"]])))
        res[hyp] = errs
        fin = [e for e in errs if math.isfinite(e)]
        st = [e for e, r in zip(errs, rows) if r["rock"] < 0.05]
        print(
            f"가설 {hyp}: 평균 {np.mean(fin):.3f} m, 중앙 {np.median(fin):.3f} m, 최대 {np.max(fin):.3f} m ({len(fin)}발)"
            f" / 차체 안정 {len(st)}발: 평균 {np.mean(st):.3f} m, 최대 {np.max(st):.3f} m"
        )
    print(
        "\n| spot | 차체 pitch/roll (°) | az / el (°) | 고도차 (m) | 떨림 (°) | A (m) | B (m) | C (m) | D (m) |\n|---|---|---|---|---|---|---|---|---|"
    )
    for i, r in enumerate(rows):
        sg = lambda a: a - 360 if a > 180 else a
        print(
            f"| {r['own_x']:.0f},{r['own_z']:.0f} | {sg(r['hull_pitch']):+.1f} / {sg(r['hull_roll']):+.1f} | "
            f"{r['actual_azimuth']:.0f} / {r['actual_elevation']:.2f} | {r['impact_y'] - r['own_y']:+.1f} | {r['rock']:.2f} | "
            + " | ".join(f"{res[h][i]:.2f}" for h in "ABCD")
            + " |"
        )


if __name__ == "__main__":
    main()
