# ============================================================
# 셀48-1: tank_autonomy/decide/planning/m5/risk.py  (M5-3 위험 지도: 적 포신 상태 -> 1 m 칸마다 L1·L2·L3)
#  - 칸마다 세 가지를 봄 (사용자 결정 2026-12-22, 엄격하게)
#      1) 보이나: 적 포탑 위(땅 + SEE_H) -> 칸의 우리 포탑 위(땅 + SEE_H) 시선이 지형·집·바위·나무 꼭대기에 안 막힘
#      2) 닿나  : 그 거리·높이 차이를 맞힐 포신 각이 [PITCH_MIN, PITCH_MAX] 안 (tank_autonomy/decide/planning/m5/ballistics, 원거리 실측 맞춤)
#      3) 겨눴나: 칸 방위와 지금 포신 좌우 각의 차이
#             L1 = 차이 <= L1_DEG (지금 조준으로 맞힘)
#             L2 = 차이 <= L1_DEG + YAW_RATE x L2_SEC (포탑을 L2_SEC 초 돌리면 맞힘)
#             L3 = 그 밖 (포탑·차체를 더 돌려야 맞힘)          1·2 중 하나라도 아니면 0 (안전)
#      포신 상하는 L1 에서도 안 봄 (상하는 1초 안에 맞출 수 있음 -> 엄격하게 L1 로 봄)
#      시뮬레이터 포탑은 360° 돎 (우리 포탑으로 확인) -> '포탑 한계' 대신 '돌리는 데 걸리는 시간' 으로 L2·L3 를 나눔
#  - 적이 가려졌을 때 (보이지 않으면 실제 값을 안 씀): 마지막으로 본 상태에서 dt 초 지남
#      위치: 마지막 위치에서 ENEMY_VMAX x dt 안, 적 영역 + AREA_PAD 안의 여러 점 (서로 먼 것부터 최대 HIDE_SAMPLES 개)
#      포신: 좌우 차이를 YAW_RATE x dt 만큼 넓힘 (몇 초면 모든 방향이 L1)       점마다 계산해서 칸마다 가장 높은 단계
#  - 계산: 적 자리에서 0.25° 간격 광선 1440개를 1 m 씩 밟으며 '지금까지 가장 높은 가림 각' 과 비교 (한 번에 약 20 ms)
#  - levels() 반환: uint8 [ix, iz] 0 안전 / 1 L3 / 2 L2 / 3 L1, AREA 칸(적 영역)은 4
# ============================================================
import math

import numpy as np

from tank_autonomy.decide.planning.common.terrain import get_terrain
from tank_autonomy.decide.planning.m5 import ballistics
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.sight import SEE_H, boxes_of

N = 300
L1_DEG = 5.0  # 지금 포신 방향 +-이 안 = L1
YAW_RATE = 40.0  # 적 포탑 좌우 °/s (같은 기종 = 우리 포탑 실측 40)
L2_SEC = 2.0  # 포탑을 이만큼 돌리면 맞히는 칸 = L2 (+-85°)
PITCH_MIN, PITCH_MAX = -5.0, 10.0  # 포신 상하 한계 (°, 실측 사거리 표와 같은 값)
TARGET_H = 1.2  # 맞는 높이 (우리 차체 가운데, 땅에서)
ENEMY_VMAX = 19.3  # 가려졌을 때 퍼지는 속도 = 같은 기종 최고 속도 (엄격)
HIDE_SAMPLES = 24  # 가려졌을 때 계산할 적 자리 수 (서로 먼 것부터: 넓을수록 띄엄띄엄 -> 근사)
HIDE_STEP = 6.0  # 그 후보 간격 (m)
RAY_DEG = 0.25
AREA_CODE = 4
# 셀49-6 (사용자 새 정의 2026-12-22): 우리는 적 포신 각도를 모르고 '적이 바라보는 방향(차체)' 만 앎
FACE_HALF = (
    60.0  # 적 포신은 차체 기준 ±60° 안에서 움직임 (팀원 적 코드) -> 바라보는 방향 ±60° = L1 부채꼴
)
FACE_TRUST = 2.0  # 가려진 뒤 마지막으로 본 방향을 믿는 시간 (초). 넘으면 방향 모름 -> 지금 위험 지도 없음 (고정 위험만)
AHEAD_V = 12.0  # 셀49-9: 보일 때 적이 바라보는 쪽으로 이 속도로 다가온다고 보고
AHEAD_SEC = (
    1.5,
    3.0,
)  #   이 시각의 자리에서도 사거리를 봄 (다가오면 사거리가 우리 쪽으로 늘어남: 실험에서 사거리 밖 145 m -> 0.3초 뒤 L1)
BODY_RATE = 40.0  # 가려진 동안 차체가 돌 수 있는 °/s (엄격: 포탑과 같게)


class RiskMap:
    def __init__(self, objs, area=None, cand_box=None):
        """area: (x, z, pad=0) -> 적 영역 안인가 (없으면 tank_autonomy/decide/planning/m5/world 의 ㄴ자). cand_box: 가려졌을 때 후보를 찾을 범위 (x0, x1, z0, z1)"""
        self.in_area = area or w.in_area
        self.T = get_terrain()
        c = np.arange(N) + 0.5
        self.X, self.Z = np.meshgrid(c, c, indexing="ij")
        self.H = self.T.heights(self.X.ravel(), self.Z.ravel()).reshape(N, N)
        top = self.H.copy()
        _, B = boxes_of(objs)
        for x0, x1, z0, z1, y in B:  # 가리는 물체 = 꼭대기 높이 기둥
            i0, i1, j0, j1 = (
                max(0, int(x0)),
                min(N, math.ceil(x1)),
                max(0, int(z0)),
                min(N, math.ceil(z1)),
            )
            top[i0:i1, j0:j1] = np.maximum(top[i0:i1, j0:j1], y)
        self.block = top
        self.area = np.vectorize(lambda x, z: self.in_area(x, z))(self.X, self.Z)
        self.shell = ballistics.load()
        x0, x1, z0, z1 = cand_box or (
            -w.AREA_PAD,
            150.0 + w.AREA_PAD,
            -w.AREA_PAD,
            150.0 + w.AREA_PAD,
        )
        self.cand = np.array(
            [
                (x, z)
                for x in np.arange(x0, x1, HIDE_STEP)
                for z in np.arange(z0, z1, HIDE_STEP)
                if 0 <= x < N and 0 <= z < N and self.in_area(x, z, pad=w.AREA_PAD)
            ]
        )
        a = np.radians(np.arange(0.0, 360.0, RAY_DEG))
        self.r = np.arange(1, int(N * 1.42) + 1, dtype=float)
        self.ray_dx, self.ray_dz = np.sin(a)[:, None] * self.r, np.cos(a)[:, None] * self.r

    # ---- 한 자리에서
    def _visible(self, e):
        """적 자리 e 에서 칸마다 시선이 뚫렸나 (bool [ix, iz])"""
        eye = self.T.height(*e) + SEE_H
        px, pz = e[0] + self.ray_dx, e[1] + self.ray_dz
        inside = (px >= 0) & (px < N) & (pz >= 0) & (pz < N)
        ix, iz = np.clip(px.astype(int), 0, N - 1), np.clip(pz.astype(int), 0, N - 1)
        blk = np.where(inside, (self.block[ix, iz] - eye) / self.r, -np.inf)
        prev = np.maximum.accumulate(np.c_[np.full(len(blk), -np.inf), blk[:, :-1]], axis=1)
        see = ((self.H[ix, iz] + SEE_H - eye) / self.r) >= prev
        dx, dz = self.X - e[0], self.Z - e[1]
        ai = np.round((np.degrees(np.arctan2(dx, dz)) % 360) / RAY_DEG).astype(int) % len(see)
        ri = np.clip(np.round(np.hypot(dx, dz)).astype(int) - 1, 0, see.shape[1] - 1)
        return see[ai, ri]

    def _reach(self, e):
        """포신 상하 한계 안에서 닿나 (bool) + 칸 방위 (°)"""
        sh = self.shell
        dx, dz = self.X - e[0], self.Z - e[1]
        x = np.maximum(np.hypot(dx, dz), 1e-3)
        dh = (self.H + TARGET_H) - (self.T.height(*e) + sh.muzzle_h)
        a, c = sh.k * x * x, dh + sh.k * x * x
        disc = x * x - 4 * a * c
        u = (x - np.sqrt(np.maximum(disc, 0))) / (2 * a)
        pitch = np.degrees(np.arctan(u))
        ok = (disc >= 0) & (pitch >= PITCH_MIN) & (pitch <= PITCH_MAX)
        return ok, np.degrees(np.arctan2(dx, dz)) % 360

    def one(self, e, gun_yaw, spread=0.0):
        """적 자리 e, 포신 좌우 gun_yaw (°, 월드 방위), 좌우를 spread° 더 넓게 -> 단계 [ix, iz]"""
        ok, brg = self._reach(e)
        ok &= self._visible(e)
        diff = np.abs((brg - gun_yaw + 180) % 360 - 180)
        lv = np.where(
            diff <= L1_DEG + spread, 3, np.where(diff <= L1_DEG + spread + YAW_RATE * L2_SEC, 2, 1)
        )
        return np.where(ok, lv, 0).astype(np.uint8)

    def one_facing(self, e, body, spread=0.0):
        """바라보는 방향(차체) 기준: L1 = ±FACE_HALF 안, L2 = 포탑 L2_SEC 초 더 돌리면, L3 = 그 밖 (모두 보이고 사거리 안일 때)"""
        ok, brg = self._reach(e)
        ok &= self._visible(e)
        diff = np.abs((brg - body + 180) % 360 - 180)
        h = FACE_HALF + spread
        lv = np.where(diff <= h, 3, np.where(diff <= h + YAW_RATE * L2_SEC, 2, 1))
        return np.where(ok, lv, 0).astype(np.uint8)

    def levels_facing(self, e, body, seen=True, dt=0.0):
        """보이면 지금 차체 방향, 가려진 지 FACE_TRUST 초 안이면 마지막 값 + 퍼짐, 그 뒤엔 None (방향 모름)"""
        if seen or dt <= 0:
            lv = self.one_facing(e, body)
            b = np.radians(body)
            for s_ in AHEAD_SEC:  # 셀49-9: 바라보는 쪽으로 다가올 자리 (적 영역 안일 때만)
                q = (e[0] + np.sin(b) * AHEAD_V * s_, e[1] + np.cos(b) * AHEAD_V * s_)
                i, j = int(min(max(q[0], 0), N - 1)), int(min(max(q[1], 0), N - 1))
                if self.area[i, j]:
                    lv = np.maximum(lv, self.one_facing(q, body))
        elif dt <= FACE_TRUST:
            lv = np.zeros((N, N), np.uint8)
            for q in self.hidden_points(e, dt):
                lv = np.maximum(lv, self.one_facing(q, body, BODY_RATE * dt))
        else:
            return None
        lv[self.area] = AREA_CODE
        return lv

    # ---- 보임 / 가려짐
    def hidden_points(self, last, dt):
        """가려진 지 dt 초: 마지막 위치에서 ENEMY_VMAX x dt 안 + 적 영역(+AREA_PAD) 안의 점들 (HIDE_STEP m 간격 후보 중 서로 먼 것부터 최대 HIDE_SAMPLES 개)"""
        R = ENEMY_VMAX * dt
        C = self.cand[np.hypot(self.cand[:, 0] - last[0], self.cand[:, 1] - last[1]) <= R]
        pts = [np.asarray(last, float)]
        if len(C):
            d = np.hypot(C[:, 0] - last[0], C[:, 1] - last[1])
            while len(pts) < HIDE_SAMPLES and d.max() > HIDE_STEP / 2:
                k = int(np.argmax(d))
                pts.append(C[k])
                d = np.minimum(d, np.hypot(C[:, 0] - C[k, 0], C[:, 1] - C[k, 1]))
        return [tuple(q) for q in pts]

    def levels(self, e, gun_yaw, seen=True, dt=0.0):
        """보이면 지금 상태 그대로, 가려졌으면 (e, gun_yaw = 마지막으로 본 값, dt = 가려진 시간) 예측 범위 전체의 가장 높은 단계"""
        if seen or dt <= 0:
            lv = self.one(e, gun_yaw)
        else:
            spread = YAW_RATE * dt
            lv = np.zeros((N, N), np.uint8)
            for q in self.hidden_points(e, dt):
                lv = np.maximum(lv, self.one(q, gun_yaw, spread))
        lv[self.area] = AREA_CODE
        return lv

    def at(self, lv, p):
        i, j = int(min(max(p[0], 0), N - 1)), int(min(max(p[1], 0), N - 1))
        return int(lv[i, j]) if lv[i, j] != AREA_CODE else 0
