# ============================================================
# stage3_verify.py : 가시선 함수가 실제 포탄 결과와 맞는지 검증
#  - logs\obstacles_*.json 중 오늘 나온 모든 장애물(중복 제거)을 모음
#  - 가장 최근 사격 기록(stage2_shots_*.csv)의 각 발에 대해
#    쏜 위치 → 우리 전차 위치 선분이 처음 들어가는 장애물과 거리를 계산
#  - 실제 결과(hit 값, 탄착 사거리)와 나란히 출력
# ============================================================
import os
import sys
import glob
import json
import pandas as pd

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
sys.path.append(os.path.join(BASE_DIR, "geometry"))
from los import segment_box_entry  # 우리가 만든 가시선 함수  # noqa: E402

PLAYER = {"x": 59.35, "z": 27.23}  # 우리 전차 위치 (2·3단계 고정)
DAY = "20261210"

# ---------- 1. 오늘 나온 장애물 모두 모으기 (같은 상자는 하나로) ----------
boxes = {}
for path in sorted(glob.glob(os.path.join(LOG_DIR, f"obstacles_{DAY}_*.json"))):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    for b in data.get("obstacles", []):
        key = tuple(round(b[k], 2) for k in ("x_min", "x_max", "z_min", "z_max"))
        boxes.setdefault(key, b)
boxes = list(boxes.values())
print(f"🧱 오늘 나온 장애물 {len(boxes)}개")
for i, b in enumerate(boxes):
    print(f"   [{i}] x {b['x_min']:.1f}~{b['x_max']:.1f}  z {b['z_min']:.1f}~{b['z_max']:.1f}")

# ---------- 2. 가장 최근 사격 기록 ----------
shot_path = sorted(glob.glob(os.path.join(LOG_DIR, "stage2_shots_*.csv")))[-1]
shots = pd.read_csv(shot_path)
print(f"\n📂 사격 기록: {os.path.basename(shot_path)}  ({len(shots)}발)\n")

# ---------- 3. 각 발마다 선분이 지나가는 장애물 계산 ----------
print(
    " 발  쏜 위치(x,z)       실제 hit      실제 탄착거리 | 선이 지나가는 장애물 (번호: 들어가는 거리)"
)
for n, r in shots.iterrows():
    fire = {"x": r["fire_x"], "z": r["fire_z"]}
    total = ((PLAYER["x"] - fire["x"]) ** 2 + (PLAYER["z"] - fire["z"]) ** 2) ** 0.5
    crossed = []
    for i, b in enumerate(boxes):
        t = segment_box_entry(fire, PLAYER, b)
        if t is not None:
            crossed.append((t * total, i))
    crossed.sort()
    crossed_txt = ", ".join(f"[{i}]: {d:.1f}" for d, i in crossed) or "없음 (보임)"
    print(
        f" {n + 1:>2}  ({fire['x']:6.1f}, {fire['z']:6.1f})  {str(r['hit']):<12}  {r['range']:7.1f}     | {crossed_txt}"
    )

print(
    "\n읽는 법: 실제 hit이 House...이면, 그 발의 '들어가는 거리' 중 하나가 실제 탄착거리와 비슷해야 함"
)
print(
    "        실제 hit이 blue면, 그때는 선이 지나가는 집이 이미 부서졌거나 아직 안 놓인 상태여야 함"
)
