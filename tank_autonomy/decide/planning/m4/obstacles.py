# ============================================================
# 셀43-1: tank_autonomy/decide/planning/m4/obstacles.py  (M4 맵 장애물 -> 주행용 상자 / 시야를 가리는 상자)
#  - 왜 필요한가
#      1) M3의 duel.boxes_from_map 은 근거리 맵 3종(Rock002, Tree003, Tree001)만 앎
#         -> M4 맵의 집 9, 벽 5, Rock001 4 (18개)가 error 없이 빠짐 = 벽으로 들이받고, 벽 뒤 적이 보이는 것으로 계산
#         -> 모르는 종류가 있으면 여기서는 바로 error
#      2) '부딪히는 것'과 '가려 주는 것'은 다름: Rock001 은 키가 약 2 m (= 적 눈높이)라 주행에서는 피하되 엄폐물로는 안 침
#  - 크기 출처
#      data/maps/<맵>_boxes.json 이 있으면 시뮬레이터가 보낸 실제 상자 (experiments.planning.m4.measure_map 이 만듦)
#      없으면 아래 표. 벽·Rock002·나무는 M2/M3 실측, House001·Rock001 가로세로는 임시값
#  - 높이: .map 의 y - DEM 높이 = 물체 반 높이 (기준점이 물체 가운데, 셀38)
#      집 +3.23 / 벽 +1.50 / Rock002 +1.50 / Rock001 +1.00
# ============================================================
import json
import math
import re

from tank_autonomy.decide.planning.common.map_loader import Obstacle
from tank_autonomy.decide.planning.common.terrain import ROOT

MAP_NAME = "m4_near_map"
MAPS = ROOT / "data" / "maps"

#           (x폭, z폭) 회전 0° 기준 / 시야를 가리나 / 90° 돌리면 폭이 바뀌나
PREFABS = {
    "Rock002": {"size": (5.0, 4.0), "cover": True, "swap": True, "measured": True},
    "Tree003": {
        "size": (1.5, 1.3),
        "cover": True,
        "swap": False,
        "measured": True,
    },  # 측정값이 이미 90° 기준 (셀36-2)
    "Tree001": {"size": (1.0, 1.0), "cover": True, "swap": False, "measured": True},
    "Wall002x5": {"size": (20.0, 0.7), "cover": True, "swap": True, "measured": True},  # M2 실측
    "House001": {
        "size": (8.0, 7.0),
        "cover": True,
        "swap": True,
        "measured": False,
    },  # 임시 (M2 '집' 크기)
    "Rock001": {
        "size": (6.0, 6.0),
        "cover": False,
        "swap": True,
        "measured": False,
    },  # 임시 / 키 2 m
}


def kind_of(name):
    return re.sub(r"_\d+$", "", name)


def boxes_path(map_name=MAP_NAME):
    return MAPS / f"{map_name}_boxes.json"


def load_objects(map_name=MAP_NAME):
    m = json.loads((MAPS / f"{map_name}.map").read_text(encoding="utf-8"))
    unknown = sorted({kind_of(o["prefabName"]) for o in m["obstacles"]} - set(PREFABS))
    if unknown:
        raise ValueError(
            f"{map_name}.map 에 크기를 모르는 장애물: {unknown} -> tank_autonomy/decide/planning/m4/obstacles.py 의 PREFABS 에 추가"
        )
    return m["obstacles"]


def load_boxes(map_name=MAP_NAME):
    """-> (전체 상자: 주행·충돌용, 가려 주는 상자: 시야용, 출처 문자열)"""
    objs = load_objects(map_name)
    path = boxes_path(map_name)
    measured = json.loads(path.read_text(encoding="utf-8"))["boxes"] if path.exists() else None
    if measured is not None and len(measured) != len(objs):
        raise ValueError(
            f"{path.name} 의 상자 {len(measured)}개 != 맵 장애물 {len(objs)}개 -> 다시 측정"
        )
    every, cover = [], []
    for i, o in enumerate(objs):
        spec = PREFABS[kind_of(o["prefabName"])]
        if measured is not None:
            b = measured[i]
            ob = Obstacle(o["prefabName"], b["x_min"], b["x_max"], b["z_min"], b["z_max"])
        else:
            w, d = spec["size"]
            r = o["rotation"]
            yaw = math.degrees(2 * math.atan2(r["y"], r["w"])) % 180
            if spec["swap"] and 45 < yaw < 135:
                w, d = d, w
            p = o["position"]
            ob = Obstacle(
                o["prefabName"], p["x"] - w / 2, p["x"] + w / 2, p["z"] - d / 2, p["z"] + d / 2
            )
        every.append(ob)
        if spec["cover"]:
            cover.append(ob)
    return (
        every,
        cover,
        ("시뮬레이터 실측" if measured is not None else "표 (House001·Rock001 임시)"),
    )
