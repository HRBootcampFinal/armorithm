# ============================================================
# 셀46-1: experiments/planning/m5/make_measure_map.py  (M5-1 측정용 맵 만들기)
#  - 왜: M5 맵에 쓸 물체는 House002, Tree004, Rock002 셋뿐 (사용자 결정 2026-12-22)
#        Rock002 는 M3 에서 이미 잼 (5.0 x 4.0 m) -> House002, Tree004 의 가로세로만 재면 됨
#        원거리 포탄도 같은 판에서 잼 -> 사격 줄(적 (20, 20) 에서 60° 방향, 230 m 가 높이 ±3 m 안) 에는 물체를 두지 않음
#  - 지형은 far_map 과 같음 (terrainIndex 5). .map 은 물체 배치만 바꿈
#  - 물체 높이(y) = 그 자리 땅 높이 + 반 높이 (far_map 에서 잰 값: House002 +5.00, Tree004 +1.52, 기준점이 물체 가운데)
#  - 종류마다 0° 2개, 90° 2개 (돌리면 가로세로가 바뀌는지도 봄). 자리는 평평하고 물이 아닌 곳
#  - 실행: python -m experiments.planning.m5.make_measure_map  -> data/maps/m5_measure.map
# ============================================================
import json
import math

from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain

OUT = ROOT / "data" / "maps" / "m5_measure.map"
HALF_H = {"House002": 5.00, "Tree004": 1.52}
PLACES = [  # (종류, x, z, 돌림 °)
    ("House002", 150.0, 220.0, 0),
    ("House002", 285.0, 240.0, 0),
    ("House002", 150.0, 250.0, 90),
    ("House002", 235.0, 255.0, 90),
    ("Tree004", 150.0, 275.0, 0),
    ("Tree004", 290.0, 260.0, 0),
    ("Tree004", 155.0, 195.0, 90),
    ("Tree004", 160.0, 232.0, 90),
]


def build():
    T = get_terrain()
    obs = []
    for i, (kind, x, z, rot) in enumerate(PLACES, 1):
        h = math.radians(rot) / 2
        obs.append(
            {
                "prefabName": f"{kind}_{i}",
                "position": {"x": x, "y": round(T.height(x, z) + HALF_H[kind], 3), "z": z},
                "rotation": {
                    "x": 0.0,
                    "y": round(math.sin(h), 7),
                    "z": 0.0,
                    "w": round(math.cos(h), 7),
                },
            }
        )
    return {"terrainIndex": 5, "obstacles": obs}


if __name__ == "__main__":
    m = build()
    OUT.write_text(json.dumps(m, indent=4), encoding="utf-8")
    print(f"[완료] 물체 {len(m['obstacles'])}개 -> {OUT}")
