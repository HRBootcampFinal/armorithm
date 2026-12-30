# ============================================================
# 셀50-13: experiments/planning/m6/m6_summary.py  (M6 맵별 실제 판 요약)
#  - 실행: python -m experiments.planning.m6.m6_summary            (모든 맵)
#          python -m experiments.planning.m6.m6_summary NewMap     (한 맵만)
#  - logs/M6/m6_<mode>_<맵>_<시각>.json 중 실제 시뮬레이터 판(port 5000)만 셈. 가짜 판은 뺌
#  - 셀50-13 전 기록(이름에 맵 없음)은 가짜 판과 섞여 있어 '맵 x 10판' 묶음에 안 넣음. 그중 실제 판 6개만 따로 한 줄로 보여 줌
# ============================================================
import json
import sys
from collections import defaultdict

import numpy as np

from tank_autonomy.decide.planning.common.config import LOGS_DIR

OUT = LOGS_DIR / "M6"


def load():
    runs = []
    for f in sorted(OUT.glob("m6_*.json")):
        try:
            r = json.loads(f.read_text(encoding="utf-8"))
        except Exception:
            continue
        if "mode" not in r or r.get("port") != 5000:  # port 없음 = 셀50-13 전 기록
            continue
        r["file"] = f.name
        r.setdefault("map", "NewMap")
        runs.append(r)
    return runs


def main():
    only = sys.argv[1] if len(sys.argv) > 1 else None
    groups = defaultdict(list)
    for r in load():
        if only and r["map"] != only:
            continue
        groups[
            (
                r["map"],
                r["mode"]
                + (" + yolo" if r.get("yolo") else "")
                + (" + 확인된 빈 길 속도" if r.get("free_mode") else ""),
            )
        ].append(r)
    print(
        "셀50-13 전 실제 판 (NewMap, 묶음에 안 넣음): known 12:02 27.9초 / lidar 12:08 실패, 12:27 43.5초, 12:51 44.3초 /"
        " lidar+yolo 13:18 39.7초, 14:23 39.8초"
    )
    if not groups:
        print("실제 판 기록 없음")
        return
    for (m, mode), rs in sorted(groups.items()):
        ok = [r for r in rs if r.get("arrived")]
        print(
            f"\n== {m} / {mode}: {len(rs)}판 (도착 {len(ok)}, 충돌 있는 판 {sum(1 for r in rs if r.get('collisions'))})"
        )
        for i, r in enumerate(rs, 1):
            dv = r.get("dev_known_plan") or [0, 0, 0]
            print(
                f"  {i:2d}. {r['file']:<34} {'도착' if r.get('arrived') else '실패'} {r['time']:5.1f}초 | 길이 {r['length']:6.1f} m"
                f" | 충돌 {r.get('collisions', 0)} | 다시 찍음 {r.get('replans', 0):2d} | 가장 가까이 {r.get('min_clear_true', 0):4.2f} m"
                f" | 다 아는 A* 와 평균 {dv[0]:.1f} / 최대 {dv[2]:.1f} m"
            )
        if ok:
            t = np.array([r["time"] for r in ok])
            L = np.array([r["length"] for r in ok])
            print(
                f"  도착한 판: 시간 평균 {t.mean():.1f}초 (최소 {t.min():.1f}, 최대 {t.max():.1f}) | 길이 평균 {L.mean():.1f} m"
                f" | 다 아는 A* 계획 {ok[0].get('known_plan')} m | 가장 가까이 최소 {min(r['min_clear_true'] for r in ok):.2f} m"
            )


if __name__ == "__main__":
    main()
