# ============================================================
# experiments/planning/m4/rear_impact.py  (후면 노출을 '포탄이 도착할 때' 기준으로 다시 셈)
#  - 실행: python -m experiments.planning.m4.rear_impact [logs/M4] [--since 1222_1730] [--only A1,A3,B1,B4]
#  - 지난 지표(rear_exposure_report.rear_row): 시각 t 에 visible, |속도| > 1, 그 시각 적이 후면 ±41° 안
#  - 새 지표: 시각 t 에 visible, |속도| > 1 인 행에서, 그때 쏜 탄이 도착할 시각 t + 거리/56.5 의
#    차체 방향·위치로 후면 여부를 판정 (적 위치도 그 시각 값)
#  - 참고 열: 비행 시간에 EXTRA_S 를 더한 값. hit_face.py 에서 결과 수신 시각 - 쏜 시각이 거리/56.5 보다
#    중앙값 약 0.4초 길었음 (수신 지연이 섞였을 수 있어 참고로만)
# ============================================================
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

from experiments.planning.m4.hit_face import SHELL_MPS, at
from experiments.planning.m4.rear_exposure_report import (
    MOVING_MPS,
    REAR_HALF_DEG,
    ROOT,
    read_track,
    rear_row,
)
from tank_autonomy.act.maneuver.rear_exposure import is_rear_exposed

EXTRA_S = 0.4


def rear_at_impact(rows, r, extra=0.0):
    if not (r["visible"] and abs(r["speed"]) > MOVING_MPS and r["ex"] is not None):
        return False
    fly = math.dist((r["x"], r["z"]), (r["ex"], r["ez"])) / SHELL_MPS + extra
    s = at(rows, r["t"] + fly)
    if s["ex"] is None:
        return False
    return is_rear_exposed(s["heading"], (s["x"], s["z"]), [(s["ex"], s["ez"])], REAR_HALF_DEG)


def count(rows):
    def total(pred):
        return round(sum(r["dt"] for r in rows if pred(r)), 1)

    return (
        total(rear_row),
        total(lambda r: rear_at_impact(rows, r)),
        total(lambda r: rear_at_impact(rows, r, EXTRA_S)),
    )


def main(argv):
    opts = {"--since": None, "--only": "A1,A3,B1,B4"}
    for k in list(opts):
        if k in argv:
            i = argv.index(k)
            opts[k] = argv[i + 1]
            argv = argv[:i] + argv[i + 2 :]
    only = set(opts["--only"].split(","))
    folder = Path(argv[0]) if argv else ROOT / "logs" / "M4"
    group = defaultdict(list)
    for js in sorted(folder.glob("m4_5_*.json")):
        sc, mode = js.stem.split("_")[2:4]
        stamp = "_".join(js.stem.split("_")[-2:])
        if sc not in only or (opts["--since"] and stamp < opts["--since"]):
            continue
        tr = js.with_name(js.stem + "_track.csv")
        if tr.exists():
            res = json.loads(js.read_text(encoding="utf-8-sig"))
            group[sc, mode].append((stamp, res["outcome"], count(read_track(tr))))
    print(
        f"| 시나리오 | 모드 | 지난 지표(초) | 새 지표: 거리/56.5(초) | 참고: 거리/56.5 + {EXTRA_S:g}(초) |"
    )
    print("| --- | --- | --- | --- | --- |")
    for (sc, mode), runs in sorted(group.items()):
        cols = [" / ".join(f"{c[2][k]:g}" for c in runs) for k in range(3)]
        means = [statistics.mean(c[2][k] for c in runs) for k in range(3)]
        print(
            f"| {sc} | {mode} | {cols[0]} (평균 {means[0]:.1f}) | {cols[1]} (평균 {means[1]:.1f}) "
            f"| {cols[2]} (평균 {means[2]:.1f}) |"
        )


if __name__ == "__main__":
    main(sys.argv[1:])
