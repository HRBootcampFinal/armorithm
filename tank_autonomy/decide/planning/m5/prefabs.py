# ============================================================
# 셀46-5: tank_autonomy/decide/planning/m5/prefabs.py  (M5 맵 물체 3종의 크기: .map 물체 -> 상자)
#  - M5 맵은 House002, Tree004, Rock002 만 씀 (사용자 결정 2026-12-22)
#  - 크기 출처
#      House002, Tree004: M5-1 시뮬레이터 실측 (logs/M5/m5_1_objects_1222_104902.json, 같은 종류 2개씩, 0°·90° 모두 같은 값)
#      Rock002: M3 실측 (tank_autonomy/decide/planning/m4/obstacles.py 와 같음)
#  - 주의: House002 의 상자 가운데는 .map 위치가 아니라 물체 앞뒤 축으로 -3.3 m 옮긴 곳
#          (0° 면 z - 3.3, 90° 면 x - 3.3 = 물체 기준 (0, -3.3) 을 물체 방향만큼 돌린 자리). 나무·바위는 가운데가 같음
#  - 높이 = 2 x (.map y - 그 자리 땅 높이): House002 10.0 m, Tree004 3.0 m, Rock002 3.0 m
# ============================================================
import math

from tank_autonomy.decide.planning.common.map_loader import Obstacle

#            (x폭, z폭) 돌림 0° 기준 / 물체 기준 상자 가운데 (x, z) / 높이 / 시야를 가리나
PREFABS = {
    "House002": {"size": (7.0, 8.0), "center": (0.0, -3.3), "height": 10.0, "cover": True},
    "Tree004": {"size": (1.0, 1.0), "center": (0.0, 0.0), "height": 3.0, "cover": True},
    "Rock002": {"size": (5.0, 4.0), "center": (0.0, 0.0), "height": 3.0, "cover": True},
    # 셀49-1: 팀 공유 원거리 맵(far_map) 그대로 쓰기 (사용자 결정 2026-12-22) -> 아래 3종도 필요. 높이 = 2 x (.map y - 땅 높이)
    "Tree003": {
        "size": (1.3, 1.5),
        "center": (0.0, 0.0),
        "height": 3.9,
        "cover": True,
    },  # M3 실측 1.5 x 1.3 (90° 기준 -> 0° 로 바꿔 적음)
    "Tree002": {
        "size": (1.0, 1.0),
        "center": (0.0, 0.0),
        "height": 2.5,
        "cover": True,
    },  # 임시: 안 잼 (Tree004 크기로 둠)
    "Wall002": {
        "size": (4.0, 0.7),
        "center": (0.0, 0.0),
        "height": 3.0,
        "cover": True,
    },  # 임시: 안 잼 (M2 실측 Wall002x5 20 x 0.7 의 1/5)
}
UNMEASURED = ("Tree002", "Wall002")


def kind_of(name):
    return name.rsplit("_", 1)[0] if name.rsplit("_", 1)[-1].isdigit() else name


def yaw_of(rotation):
    """.map 사원수 -> 돌림 (°, 위에서 볼 때 시계방향 = 시뮬레이터 방위와 같은 방향)"""
    return math.degrees(2 * math.atan2(rotation["y"], rotation["w"])) % 360


def box(obj):
    """.map 물체 하나 -> Obstacle (축에 맞춘 상자). 90° 단위로만 돌린다고 봄"""
    spec = PREFABS[kind_of(obj["prefabName"])]
    yaw = yaw_of(obj["rotation"])
    a = math.radians(round(yaw / 90.0) * 90.0)
    w, d = spec["size"]
    if round(yaw / 90.0) % 2:
        w, d = d, w
    cx, cz = spec["center"]
    ox, oz = cx * math.cos(a) + cz * math.sin(a), -cx * math.sin(a) + cz * math.cos(a)
    p = obj["position"]
    x, z = p["x"] + ox, p["z"] + oz
    return Obstacle(obj["prefabName"], x - w / 2, x + w / 2, z - d / 2, z + d / 2)
