"""히트박스 측정 (HB): 적 전차를 향해 겨냥점을 바꿔 가며 쏜 발들 -> 적 기준 좌표의 충돌 상자.

발마다
  - 궤적: ballistics 모델 (정지 사격 오차 약 0.1 m)
  - 적 좌표계: 적 위치 원점, 적 차체 자세 (enemyBodyX/Y/Z)로 돌림. x 오른쪽, y 위, z 앞
  - enemy에 맞은 발: 보고된 충돌점 (적 좌표). 빗나간 발: 궤적이 적 곁을 지난 자리
충돌면은 상자가 아니라 전차 모양이라, 보는 방향·높이별 실루엣 가장자리를
맞은 발(안)과 빗나간 발(밖)의 옆 위치로 묶는다.

실행: exp -m experiments.ballistics.hitbox [실험ID=HB]
"""

import csv
import re
import sys

import numpy as np

from experiments.ballistics.ballistics import CONST, barrel_direction, hull_rotation
from experiments.ballistics.fit_constants import DATA, load


def enemy_of(note):
    m = re.search(
        r"enemy=([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),hp(\d+)", note
    )
    a = re.search(r"aim=([-\d.]+),([-\d.]+)", note)
    v = [float(x) for x in m.groups()]
    return np.array(v[:3]), v[3:6], int(v[6]), (float(a.group(1)), float(a.group(2)))


def path(r, c=CONST, dt=0.0005, t_max=1.5):
    """정지 사격 궤적 점들 (월드)"""
    u = barrel_direction(
        r["actual_azimuth"], r["actual_elevation"], r["hull_yaw"], r["hull_pitch"], r["hull_roll"]
    )
    p0 = (
        np.array([r["own_x"], r["own_y"], r["own_z"]])
        + hull_rotation(r["hull_yaw"], r["hull_pitch"], r["hull_roll"]) @ [c.px, c.h, c.pz]
        + c.d * u
    )
    t = np.arange(0, t_max, dt)[:, None]
    return p0 + c.v0 * u * t + 0.5 * np.array([0, -c.g, 0]) * t**2


def silhouette(rows, raw):
    """보는 방향·높이별 실루엣 가장자리: 궤적이 적 중심을 지나는 시선 수직면에서 옆 위치 s(쏘는 쪽에서 오른쪽 +)"""
    out = []
    for r in rows:
        E, (ey, _, _), _, _ = enemy_of(raw[r["shot_id"]]["note"])
        P = path(r)
        o = np.array([r["own_x"], r["own_y"], r["own_z"]])
        los = (E - o) * [1, 0, 1]
        los /= np.linalg.norm(los)
        right = np.array([los[2], 0.0, -los[0]])
        k = int(np.argmin(np.abs((P - E) @ los)))  # 시선 방향으로 적 중심과 같은 자리
        rel = (
            np.degrees(np.arctan2(*(o - E)[[0, 2]])) - ey + 180
        ) % 360 - 180  # 적 정면 기준 쏜 자리 방위
        out.append(
            {
                "id": r["shot_id"],
                "aspect": rel,
                "s": float((P[k] - E) @ right),
                "y": float(P[k][1] - E[1]),
                "hit": r["obj"] == "enemy",
            }
        )
    groups = {
        "정면": lambda a: abs(a) < 25,
        "측면": lambda a: 65 < abs(a) < 115,
        "후면": lambda a: abs(a) > 155,
        "사선 45°": lambda a: 25 <= abs(a) <= 65,
    }
    bands = {"차체 높이 (0.0~0.8 m)": (0.0, 0.8), "포탑 높이 (0.8~1.6 m)": (0.8, 1.6)}
    print(
        "\n| 방향 | 높이 | 발 수 | 왼쪽 가장자리 (m) | 오른쪽 가장자리 (m) | 반폭 (m) |\n|---|---|---|---|---|---|"
    )
    res = {}
    for gname, g in groups.items():
        for bname, (y0, y1) in bands.items():
            sel = [x for x in out if g(x["aspect"]) and y0 <= x["y"] < y1]
            if not sel:
                continue
            hs = [x["s"] for x in sel if x["hit"]]
            if not hs:
                continue
            ms_l = [x["s"] for x in sel if not x["hit"] and x["s"] < min(hs)]
            ms_r = [x["s"] for x in sel if not x["hit"] and x["s"] > max(hs)]
            l_in, l_out = min(hs), (max(ms_l) if ms_l else None)
            r_in, r_out = max(hs), (min(ms_r) if ms_r else None)
            lo = (r_in - l_in) / 2
            hi = (r_out - l_out) / 2 if (l_out is not None and r_out is not None) else None
            fmt = lambda a, b: f"{a:+.2f} ~ {b:+.2f}" if b is not None else f"{a:+.2f} ~ ?"
            print(
                f"| {gname} | {bname} | {len(sel)} | {fmt(l_in, l_out)} | {fmt(r_in, r_out)} | {lo:.2f} ~ {hi:.2f} |"
                if hi
                else f"| {gname} | {bname} | {len(sel)} | {fmt(l_in, l_out)} | {fmt(r_in, r_out)} | ≥ {lo:.2f} |"
            )
            res[(gname, bname)] = (lo, hi)
    return out, res


def main():
    exp = sys.argv[1] if len(sys.argv) > 1 else "HB"
    with open(DATA / "shots.csv", encoding="utf-8") as f:
        raw = {r["shot_id"]: r for r in csv.DictReader(f)}
    rows = [r for r in load(exp.split(","))]
    shots = []
    for r in rows:
        E, (ey, ep, er), hp, aim = enemy_of(raw[r["shot_id"]]["note"])
        R = hull_rotation(ey, ep, er)
        P = path(r)
        imp = np.array([r["impact_x"], r["impact_y"], r["impact_z"]])
        P = P[
            : int(np.argmin(np.linalg.norm(P - imp, axis=1))) + 1
        ]  # 착탄점에서 자름 (땅 밑 궤적 제외)
        q = (P - E) @ R  # 적 좌표 (R^T (p - E))
        hit = r["obj"] == "enemy"
        hq = (imp - E) @ R
        # 궤적이 적 중심에 가장 가까운 점 (수평)
        k = int(np.argmin(np.hypot(q[:, 0], q[:, 2])))
        shots.append(
            {
                "id": r["shot_id"][-3:],
                "spot": (round(r["own_x"]), round(r["own_z"])),
                "aim": aim,
                "hit": hit,
                "obj": r["obj"],
                "hq": hq,
                "q": q,
                "near": q[k],
                "hp": hp,
                "rock": r["rock"],
            }
        )

    print(f"{exp}: {len(shots)}발, 적중 {sum(s['hit'] for s in shots)}")
    print(
        "\n| shot | 자리 | 겨냥 (옆, 높이) | 결과 | 적 좌표 착탄점 x / y / z (m) | 적 중심 최근접 궤적 x / y / z (m) | hp |\n|---|---|---|---|---|---|---|"
    )
    for s in shots:
        h = " / ".join(f"{v:+.2f}" for v in s["hq"]) if s["hit"] else "—"
        n = " / ".join(f"{v:+.2f}" for v in s["near"])
        print(
            f"| {s['id']} | {s['spot'][0]},{s['spot'][1]} | {s['aim'][0]:+.1f}, {s['aim'][1]:.1f} | {s['obj']} | {h} | {n} | {s['hp']} |"
        )

    silhouette(rows, raw)


if __name__ == "__main__":
    main()
