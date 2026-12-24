# ============================================================
# 셀47-1: tank_autonomy/decide/planning/m5/sight.py  (M5 시야: 지형 + 장애물 높이, 거리 제한 없음)
#  - M4 의 tank_autonomy/decide/planning/m4/sight.Sight 와 같은 계산 (3D 시선: 땅 + SEE_H 끼리, 장애물은 꼭대기 높이까지 가림)
#    다른 점: 1) 맵 물체를 tank_autonomy/decide/planning/m5/prefabs 로 읽음 (House002 상자 가운데 치우침 포함)
#             2) 150 m 제한 없음 (원거리)
#  - 높이: 상자 꼭대기 = .map y(물체 가운데) + 높이 절반 (House002 10 m, Tree004·Rock002 3 m). 비탈에 둔 집도 맞게
#  - exposed(us, enemy): 적 포탑 높이(LOOK_H 위)의 폭 전체가 보이나 = "화면 안에 포신이 다 보임" 의 시선 부분 (화면 각도는 따로)
# ============================================================
import json
import math

import numpy as np

from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.m4 import sight as s4
from tank_autonomy.decide.planning.m5 import prefabs as pf

SEE_H, LOOK_H, HALF_W, EDGE = s4.SEE_H, s4.LOOK_H, s4.HALF_W, s4.EDGE
FOV = s4.FOV


def load_objects(name="m5_far"):
    """data/maps/<name>.map 의 물체 목록"""
    return json.loads((ROOT / "data" / "maps" / f"{name}.map").read_text(encoding="utf-8"))[
        "obstacles"
    ]


def boxes_of(objs):
    """.map 물체 목록 -> (주행용 Obstacle 목록, 시야용 배열 [x0, x1, z0, z1, 꼭대기 높이])"""
    every, rows = [], []
    for o in objs:
        b = pf.box(o)
        every.append(b)
        if pf.PREFABS[pf.kind_of(o["prefabName"])]["cover"]:
            k = pf.kind_of(o["prefabName"])
            rows.append(
                [
                    b.x_min,
                    b.x_max,
                    b.z_min,
                    b.z_max,
                    o["position"]["y"] + pf.PREFABS[k]["height"] / 2,
                ]
            )  # 꼭대기 = 가운데 y + 높이 절반
    return every, np.array(rows, float).reshape(-1, 5)


class Sight(s4.Sight):
    def __init__(self, objs):
        self.T = get_terrain()
        self.every, self.B = boxes_of(objs)

    def exposed(self, us, enemy):
        """적 포탑이 폭 전체로 드러났나 (거리 제한 없음, 방향은 안 봄)"""
        L = math.dist(us, enemy)
        if L < 1e-6 or not self.clear(us, enemy):
            return False
        nx, nz = (enemy[1] - us[1]) / L, -(enemy[0] - us[0]) / L
        n = max(3, int(L / 0.5) + 1)
        q = np.linspace(0.0, 1.0, n)[1:-1]
        y0, y1 = self.T.height(*us) + SEE_H, self.T.height(*enemy) + LOOK_H
        y = y0 + (y1 - y0) * q
        for w in (-HALF_W, 0.0, HALF_W):
            x = us[0] + (enemy[0] + w * nx - us[0]) * q
            z = us[1] + (enemy[1] + w * nz - us[1]) * q
            if np.any(self.T.heights(x, z) >= y):
                return False
            B = self.B
            if len(B):
                X, Z = x[:, None], z[:, None]
                if np.any(
                    (X >= B[:, 0] - EDGE)
                    & (X <= B[:, 1] + EDGE)
                    & (Z >= B[:, 2] - EDGE)
                    & (Z <= B[:, 3] + EDGE)
                    & (y[:, None] < B[:, 4])
                ):
                    return False
        return True

    def mutual(self, a, b):
        return self.clear(a, b)
