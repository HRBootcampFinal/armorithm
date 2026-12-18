# ============================================================
# 셀43-8: tank_autonomy/decide/planning/m4/sight.py  (M4 시야: 지형 + 장애물 '높이' / 적 발견 판정)
#  - 왜 필요한가
#      M3의 VisField 는 장애물을 '끝없이 높은 벽'으로 봄 -> 언덕 위에서 3 m 벽 너머가 안 보이는 것으로 계산됨
#      M4 는 '언덕 밑에서 올라오는 적'까지 다루므로 시선을 3D 로 봐야 함
#  - 장애물 높이: .map 의 y 는 물체 가운데 -> 꼭대기 = y + (y - 그 자리 땅 높이)   (집 약 6.5 m, 벽·Rock002 3 m)
#  - 가려 주는 것: obstacles.load_boxes 의 cover 상자만 (Rock001 은 키 2 m 라 제외)
#  - 시선: 우리 포탑 위(땅 + SEE_H) <-> 적 포탑 위(땅 + SEE_H). 양 끝 높이가 같아서 '우리가 보이면 적도 봄'
#  - 셀44-11: 발견 = '카메라 화면에 적 포탑이 실제로 보임' (사용자 지적: A5·B1 에서 안 보이는데 피함)
#      전: 앞쪽 180° + 포탑 꼭대기 한 점만 보이면 발견 -> 화면 밖(B1 30°), 능선 위 꼭대기만(B1), 집 모서리에 딱 붙은 적(A5)도 발견으로 침
#      지금: 150 m 안 + 화면 안(FOV) + 포탑 높이(LOOK_H)의 폭 전체(왼쪽·가운데·오른쪽)가 다 보임 + 장애물에서 EDGE 여유
#      적이 우리를 보고 쏠 수 있는지(mutual)는 전과 같이 한 점만 보여도 참 = 엄격한 쪽
# ============================================================
import math

import numpy as np

from tank_autonomy.decide.planning.common.terrain import get_terrain
from tank_autonomy.decide.planning.m4 import obstacles as ob

SEE_H = 2.3  # 포탑 위 높이 (땅에서, 임시)
RANGE = 150.0  # 근거리 기준
FOV = 48.0  # 적 가운데가 정면 ±24° 안 = 전차 전체가 화면 안. 카메라는 좌우 약 52° (셀44-12: A5 사진 속 집·바위 위치로 계산)
LOOK_H = 1.4  # 이 높이부터 위(포탑·포신)가 보여야 포신 방향을 알 수 있음 (m, 땅에서)
HALF_W = 1.5  # 적 폭의 절반 (m)
EDGE = 0.7  # 장애물 모서리에서 이만큼은 떨어져 보여야 함 (m)
STEP = 1.0  # 지형 검사 간격 (m)


class Sight:
    def __init__(self, map_name=ob.MAP_NAME):
        self.T = get_terrain()
        objs = ob.load_objects(map_name)
        every = ob.load_boxes(map_name)[0]
        rows = []
        for o, b in zip(objs, every):
            if ob.PREFABS[ob.kind_of(o["prefabName"])]["cover"]:
                p = o["position"]
                rows.append(
                    [b.x_min, b.x_max, b.z_min, b.z_max, 2 * p["y"] - self.T.height(p["x"], p["z"])]
                )
        self.B = np.array(rows).reshape(-1, 5)

    def _ends(self, a, b):
        return self.T.height(*a) + SEE_H, self.T.height(*b) + SEE_H

    def terrain_clear(self, a, b):
        n = max(3, int(math.dist(a, b) / STEP) + 1)
        t = np.linspace(0.0, 1.0, n)[1:-1]
        ya, yb = self._ends(a, b)
        ground = self.T.heights(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        return bool(np.all(ground < ya + (yb - ya) * t))

    def obstacles_clear(self, a, b):
        """시선이 상자 위를 지나가는 구간 [t0, t1] 을 구하고, 그 구간에서 시선이 꼭대기보다 낮으면 가려짐"""
        if not len(self.B):
            return True
        t0, t1 = np.zeros(len(self.B)), np.ones(len(self.B))
        for axis, lo, hi in ((0, 0, 1), (1, 2, 3)):
            d = b[axis] - a[axis]
            if abs(d) < 1e-9:
                out = (a[axis] < self.B[:, lo]) | (a[axis] > self.B[:, hi])
                t1 = np.where(out, -1.0, t1)
            else:
                u, w = (self.B[:, lo] - a[axis]) / d, (self.B[:, hi] - a[axis]) / d
                t0, t1 = np.maximum(t0, np.minimum(u, w)), np.minimum(t1, np.maximum(u, w))
        hit = t0 <= t1
        if not hit.any():
            return True
        ya, yb = self._ends(a, b)
        lowest = np.minimum(ya + (yb - ya) * t0[hit], ya + (yb - ya) * t1[hit])
        return bool(np.all(lowest >= self.B[hit, 4]))

    def clear(self, a, b):
        return self.obstacles_clear(a, b) and self.terrain_clear(a, b)

    def clear_many(self, P, b):
        """여러 점 P (N, 2) -> 한 점 b 시선을 한꺼번에 (clear 와 같은 계산, 셀44-8: 판단을 빠르게)"""
        P, b = np.asarray(P, float).reshape(-1, 2), np.asarray(b, float)
        N = len(P)
        if not N:
            return np.zeros(0, bool)
        ya, yb = self.T.heights(P[:, 0], P[:, 1]) + SEE_H, self.T.height(*b) + SEE_H
        ok = np.ones(N, bool)
        if len(self.B):
            t0, t1 = np.zeros((N, len(self.B))), np.ones((N, len(self.B)))
            for axis, lo, hi in ((0, 0, 1), (1, 2, 3)):
                a = P[:, axis][:, None]
                dd = b[axis] - a
                dd = np.where(np.abs(dd) < 1e-9, 1e-9, dd)
                u, w = (self.B[:, lo] - a) / dd, (self.B[:, hi] - a) / dd
                t0, t1 = np.maximum(t0, np.minimum(u, w)), np.minimum(t1, np.maximum(u, w))
            A = ya[:, None]
            lowest = np.minimum(A + (yb - A) * t0, A + (yb - A) * t1)
            ok = ~((t0 <= t1) & (lowest < self.B[:, 4])).any(axis=1)
        n = np.maximum(3, (np.hypot(P[:, 0] - b[0], P[:, 1] - b[1]) / STEP).astype(int) + 1)
        k = np.arange(1, n.max() - 1)
        t = k[None, :] / (n[:, None] - 1)
        use = k[None, :] < n[:, None] - 1
        t = np.where(use, t, 0.5)
        g = self.T.heights(P[:, :1] + (b[0] - P[:, :1]) * t, P[:, 1:] + (b[1] - P[:, 1:]) * t)
        return ok & ~(use & (g >= ya[:, None] + (yb - ya[:, None]) * t)).any(axis=1)

    def mutual(self, a, b):
        """150 m 안이고 시선이 뚫렸나 (방향은 안 봄: 적 쪽 판정)"""
        return math.dist(a, b) <= RANGE and self.clear(a, b)

    def exposed(self, us, enemy):
        """적 포탑이 폭 전체로 드러났나 (방향은 안 봄)"""
        L = math.dist(us, enemy)
        if L > RANGE or L < 1e-6 or not self.clear(us, enemy):
            return False
        nx, nz = (enemy[1] - us[1]) / L, -(enemy[0] - us[0]) / L  # 시선에 직각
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

    def in_view(self, us, heading, enemy):
        bearing = math.degrees(math.atan2(enemy[0] - us[0], enemy[1] - us[1]))
        return abs((bearing - heading + 180) % 360 - 180) <= FOV / 2

    def detect(self, us, heading, enemy):
        """우리 카메라에 적 포탑이 보이나"""
        return self.in_view(us, heading, enemy) and self.exposed(us, enemy)

    def why_hidden(self, a, b):
        """안 보이는 이유: '' 보임 / '장애물' / '지형' / '둘 다'"""
        o, t = self.obstacles_clear(a, b), self.terrain_clear(a, b)
        return {
            (True, True): "",
            (False, True): "장애물",
            (True, False): "지형",
            (False, False): "둘 다",
        }[o, t]
