# ============================================================
# 셀39-8: tank_autonomy/decide/planning/m3/duel.py  (결투 미리 돌려보기: 진지로 숨기 vs 회피기동, 적 포신 추적까지 흉내)
#  - 왜 필요한가
#      M3 규칙(다시 정함): 적은 늘 우리를 겨눌 수 있음 / 불리 = T우리 = T적 + 한 틱(0.55초)
#      1순위: 적이 조준 끝내고 쏘기 전에 진지(적에게 안 보이는 자리)로 숨기
#      2순위: 그 시간 안에 갈 진지가 없으면 '적 조준이 더 오래 걸리는 방향'으로 회피기동 -> 다음 틱에 다시 판단
#      -> 움직임 후보마다 "우리가 이렇게 움직이면, 적 포신이 언제 우리를 따라잡나"를 0.1초 단위로 미리 돌려봄
#  - 셀36-5 시험에서 배운 것
#      a) 판단이 1388 ms 걸려 출발이 1초 넘게 늦음 -> 이번엔 '느린 계산은 미리, 판단은 빠르게'
#         - 시야 지도(VisField): 적 자리가 정해지면 1 m 칸마다 '적에게 보이나'를 한 번에 계산 (장애물 + 지형)
#           -> 판단 중에는 칸을 읽기만 함 (A*·시야 계산을 매번 안 함)
#      b) 숨는 자리는 '시야 지도에서 3점 모두 안 보이는 칸' 중 가까운 것 -> 바위 뒤뿐 아니라 언덕 뒤·움푹한 곳도 자동 포함
#  - 구성
#      VisField        : 적 자리 기준 보이는 칸 지도 (2D 장애물 가림 + 지형 가림, 셀38)
#      simulate()      : 우리 전차 움직임 흉내 (셀34·셀36 실측: 가속·후진·제동·제자리 회전, 명령은 틱마다)
#      enemy_chase()   : 적 포신이 우리를 쫓아오는 흉내 (반응 0.5 + 명령 지연 0.55 + 좌우 40°/s + 위아래 6/3.5°/s, 지형 한계)
#      decide()        : 숨기 후보(전진·후진) 전부 + 회피 후보 16개를 돌려보고 고름
#  - 판단 기준
#      숨기 후보: '중심이 가려지는 시각' < '적 조준 완료 시각' 이면 가능 -> 여유(= 적 조준 - 숨음)가 가장 큰 것
#      가능한 게 없으면 회피 후보: 적 조준 완료가 가장 늦어지는 것 (그동안 숨어지면 더 좋음)
#  - 셀39에서 바뀐 점
#      명령 반영 시각: 39는 '판단한 틱의 다음 틱에 명령을 정하고 그다음 틱에 반영'(두 틱 늦음)으로 흉내냈음
#      -> 실제 서버는 판단한 틱에 바로 명령을 보내고, 시뮬레이터가 한 틱 뒤에 반영 (셀37)
#      -> 판단 시각(t=0)에 첫 명령을 정하고 0.55초 뒤부터 반영하게 고침 (배치 C 재현: 숨음 2.1초 -> 1.6초)
#      숨음 시각: 숨었다가 다시 보이면 무효 (빠르게 달려 좁은 그림자를 지나쳐 버리는 경우, 셀36-6 모의에서 발견)
#  - 셀39-1에서 바뀐 점 (셀36-6 실제 시험: 시속 14로 좁은 언덕 그림자에 들어갔다가 지나쳐 멈춰서 다시 보임)
#      a) '미리 브레이크': 숨기 계획은 "지금 STOP을 보내면 멈출 자리"가 3점 모두 가려질 때 STOP (hide_stop_now)
#         멈출 자리 = 지금 위치 + 제동 거리(v² / 2·27 × 1.1 + 0.5 m), 진행 방향으로 (앞뒤 0.75 m도 숨는 곳이어야 함)
#         (36-6은 '지금 숨었나'만 보고 STOP -> 0.55초마다 확인하니 시속 14면 그사이 7.7 m를 지나감 + 제동 3 m)
#      b) 흉내도 실제 서버처럼 '틱마다'만 결정 (39-1은 0.1초마다 확인하고 바로 멈춰서 너무 낙관적이었음)
#         -> 너무 빨라 좁은 그림자에 못 멈추는 계획은 흉내에서 '다시 보임'이 되어 자동으로 걸러짐
#         + 흉내가 끝난 자리도 앞뒤 0.75 m가 숨는 곳이어야 '숨음'으로 인정
#      c) 명령은 보낸 틱에 바로 반영으로 고침 (36-6 실제: 속도 14에서 STOP -> 3.2 m 만에 멈춤 = 지연 없음)
#         -> 39-1의 '한 틱 지연'은 지움 (셀37의 0.55초는 '다음 틱에야 각도를 읽어서' 생긴 값이었음)
#  - 셀39-2에서 바뀐 점 (셀36-7 P1 실제 시험: 14.7초에 중심은 숨었는데, '더 좋은 숨는 자리'로 옮기다 그림자를 벗어나 맞음)
#      d) 이미 숨은(중심 안 보임) 상태에서는 '흉내 궤적이 한 번도 안 보이는' 계획만 허용
#         -> 그런 계획이 없으면 '제자리 정지(hold)' (적 조준이 끝난 뒤엔 한 번만 보여도 맞음)
#      e) 방향 바꾸기는 STOP -> 속도 0.5 미만 -> 반대 명령 (실제: 속도 9.1에서 S를 보냈는데 0.55초 뒤 9.5 = 거의 안 줄어듦)
#         흉내도 '반대 명령 중 감속'을 1.0으로 (예전 27 = STOP처럼 계산해서 너무 낙관적이었음)
#      f) 도착 브레이크: 예상 멈춤 자리가 숨는 곳이고 다음 틱이면 목표를 지나칠 때 -> STOP (39-4에서 정리)
#         (36-7은 앞뒤 0.75 m까지 다 숨어야 해서 좁은 그림자에서는 한 번도 안 걸렸음 = [브레이크] 0번)
#      g) 숨는 자리 후보는 '주변 ±1 m도 숨는 칸'(깊은 자리) 먼저 -> 조금 지나치거나 못 미쳐도 숨음
#      h) '숨음' = 3점 + 그 사이 1 m 간격까지 (전차 폭 전체 9점): 나무 사이 틈으로 1 m 폭 시선 줄이 지나가는 곳이 있음
#         (36-7 P1에서 적이 우리를 본 (123.4, 65.6)이 바로 그 시선 줄 위)
#  - 셀39-3에서 바뀐 점 (셀36-8 P1 실제 시험: 후진 숨기를 골랐다가 0.55초 뒤 예측이 0.1초 나빠지자 회피로 바꾸고,
#                        회피하려고 차체를 돌리다 맞음)
#      i) 회피 후보끼리 비기면 '차체를 안 돌려도 되는 것'(지금 차체 방향 ±45° 안)을 먼저
#         (돌리는 데 1초 넘게 걸리는데 흉내에서는 비슷하게 나와 고르는 일이 생겼음)
#      j) commit(): 하던 숨기 계획을 버릴지 정하는 규칙 (서버가 씀)
#         - 하던 계획의 여유가 -COMMIT_SLACK(0.6초)보다 나쁘지 않으면 계속 (예측 오차 안의 차이로는 안 바꿈)
#         - 바꾸는 건 '새 계획이 가능 + 여유가 KEEP_MARGIN(0.5초) 넘게 더 좋을 때'만
#      k) 제동: 감속 27 -> 30 (36-6 실측), 흉내 이동은 0.1초 평균 속도로, 미리 브레이크의 제동 거리는 덧붙임 없이
#         (39-3은 '×1.1 + 0.5 m'로 1 m쯤 일찍 서서 숨는 자리 바로 앞 '중심만 숨는 곳'에 멈춤 -> 그 계획을 '불가'로 봄)
#  - 셀39-4에서 바뀐 점 (P4 준비: 적도 달리다 마주침 -> 적 자리가 발견 순간에야 정해짐)
#      l) VisField(window=(x, z, 반경)): 우리 근처만 계산 (전체 300 m는 약 300 ms -> 반경 60 m는 약 1/6)
#         창 밖 칸은 '보임'으로 둠 (모르는 곳은 위험하다고 보는 쪽)
#      m) line_visible(): 칸 지도 없이 두 점 사이 시야 한 번 검사 (적이 달리는 동안 매 틱 씀, VisField와 같은 기준)
#      n) DuelPlanner(window=...): 창 안만 준비 (막힌 칸 표시도 창 안만)
#      o) 숨은 상태에서 새 숨는 자리를 고를 때 '차체를 안 돌려도 되는 것' 먼저 (36-9 P2: 숨은 뒤 돌리다 8.9초)
#  - 셀39-6에서 바뀐 점 (P2 실제 시험 2번: 발견하자마자 '못 숨음 -> 전진 회피', 실제로 7.8초 동안 보임)
#      p) 원인: 흉내의 충돌 검사가 '경로 계획용 칸'(장애물 둘레 5 m를 막힌 칸으로 칠함)을 썼음
#         -> 발견 자리 (123.7, 31.6)이 바위에서 4.7 m = 막힌 칸 안 -> 흉내 속 전차가 한 걸음도 못 움직임
#         -> 숨기 후보 16개가 전부 '못 숨음' (실제로는 2 m만 후진하면 숨는 자리)
#         -> 고침: 흉내 충돌은 '실제 몸통' 기준 칸(장애물 + 2 m, 전차 반폭 약 1.7 m)으로 따로 봄 (hard_grid)
#            이미 그 칸 안에 있으면 나가는 움직임은 허용 (그 칸 안에서 얼어붙지 않게)
#            경로 찾기(A*)는 그대로 5 m 여유 칸 사용
#         -> 같은 상태 재현: 못 숨음 -> 후진 숨기 (숨음 2.3초, 폭 전체 3.2초)
#  - 셀39-7에서 바뀐 점 (P2 실제 시험: 바위 5 m 안 (123.8, 31.8)에서 발견 -> '회피 180° 후진'만 고르고, 중심만 숨은 채 제자리 정지)
#      q) 원인: 39-6은 흉내 충돌만 몸통 기준으로 바꿈, 숨는 자리까지 '경로 만들기'(_path)는 여전히 5 m 여유 칸
#         -> 출발점이 막힌 칸이면 seg_free도 astar도 실패 -> 숨는 자리 8곳이 전부 경로 없음 = 숨기 후보 0개
#         -> 숨은 뒤 판단(_decide_hidden)도 같은 _path라서 옮겨 갈 계획이 없어 제자리 정지
#         -> 고침 1: seg_free 실패 시 몸통 기준 칸(vf.hard, 장애물 + 2 m)으로 직선 검사 (_seg_hard_free) -> 비면 직선
#            이미 그 칸 안이면 처음 HARD_EXIT m 안에 빠져나오는 것만 허용 (장애물을 뚫고 반대편으로 나가는 직선 방지)
#         -> 고침 2: 그래도 없고 출발점이 막힌 칸이면, 가까운 빈 칸(반경 8 m, 직선이 몸통 기준으로 빔)으로 나간 뒤 거기서 A*
#  - 셀39-8에서 바뀐 점 (39-7 뒤 P2 실제 시험: 2.5초에 중심이 숨자 목표를 (132,22) -> (120,22)로 바꿔 멈추고 25° 돌림,
#                        폭 전체 숨기까지 5.6초 / 적은 4.8초에 조준 완료, 그때 9점 중 2점이 보임)
#      r) 원인: 하던 계획을 다시 흉내 낼 때 늘 경로점 1번부터 시작
#         (39-6까지는 경로가 대부분 [지금, 목표]라 안 드러남, 39-7부터 '빈 칸으로 나간 뒤 A*' = 점 여러 개)
#         -> 이미 지나온 경로점(3.4 m 뒤)으로 되돌아가는 걸로 계산 -> '못 숨음' -> 잘 하던 후진을 버림
#         (같은 틱을 2번부터 흉내 내면 0.6초 뒤 폭 전체 숨음)
#         -> 고침: simulate / _eval / commit 에 wi(지금 향하는 경로점 번호)를 받음, 서버는 plan_wi를 넘김 (36-12)
#  - 실행(자체 시험): python -m tank_autonomy.decide.planning.m3.duel
# ============================================================
import json
import math
import re
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.common.terrain import EYE_H, get_terrain
from tank_autonomy.decide.planning.m3.safe_checkpoint import seg_free

# ---------------- 우리 전차 (실측) ----------------
FWD_ACC, FWD_MAX = 2.3, 19.3  # 전진 가속 / 최고 속도 (M1 실측)
REV_ACC, REV_MAX = 2.4, 8.4  # 후진 가속 / 최고 속도 (셀34)
BRAKE_DEC = 30.0  # STOP 감속 (36-6 실측: 속도 14에서 3.2 m에 멈춤 = 30.6, 셀34의 27보다 정확)
COAST_DEC = 1.0  # 앞으로 가는 중 S (또는 뒤로 가는 중 W) 감속: 거의 안 줄어듦 (36-7 실측, 그래서 반대 명령 전엔 STOP)
TURN_RATE = 40.0  # 제자리 회전 °/s
TICK = 0.55  # 명령 주기 = 명령 반영 지연
DT = 0.1  # 흉내 시간 간격 (0.05와 결과 차이 0.1초 이내, 계산은 절반)
TURN_TOL, TURN_TOL_REV, MOVING_TOL = 12.0, 25.0, 20.0  # 셀36-4와 같은 회전 기준
WP_REACH = 3.0

# ---------------- 적 포신 (셀37 실측 + 셀23-8) ----------------
E_REACT = 0.5  # 보고 나서 반응
E_YAW_RATE = 40.0
E_PITCH_UP, E_PITCH_DOWN = 6.0, 3.5
E_YAW_TOL, E_PITCH_TOL = 1.0, 1.5  # 발사 조건 (셀23-8)

# ---------------- 시야 ----------------
ENEMY_RANGE = 150.0
VIS_RES = 1.0  # 시야 지도 칸 (m)
TARGET_H = 1.8  # '보인다' = 적 눈(땅 + 2.0)에서 우리 윗몸(땅 + 1.8)까지 안 가림 (보수적)
VIS_SHRINK = 0.5  # 바위·집 상자를 각 변 0.5 줄여서 봄 (셀36-2)
SPREAD = 3.5  # 숨음 3점 좌우 간격 (셀36-2)

# ---------------- 후보 ----------------
HIDE_RADIUS = 40.0  # 숨는 자리를 찾는 반경
HIDE_K = 8  # 숨는 자리 후보 수 (가까운 순, 서로 4 m 이상 떨어진 것)
HIDE_SEP = 4.0
DEEP = 1.0  # 깊은 숨는 자리: 주변 ±1 m(앞뒤좌우)도 3점 숨음
CLEAN_PAD = (
    1.0  # 숨은 뒤 이동: 궤적의 폭 방향 ±1 m까지 안 보여야 (실제 전차는 경로에서 1 m 안팎 벗어남)
)
EVADE_DIRS = 8  # 회피 방향 수 (45°마다) × 전진/후진 = 16
EVADE_SEC = 2.2  # 회피기동 길이 (4틱) -> 그다음 틱에 다시 판단
HORIZON = 10.0  # 흉내 최대 시간
COMMIT_SLACK = 0.6  # 하던 숨기 계획: 여유가 이것보다 나빠지기 전까지는 계속 (예측 오차 ±0.5초)
KEEP_MARGIN = 0.5  # 새 계획으로 바꾸려면 여유가 이만큼 넘게 좋아야 함


def _bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def _adiff(a, b):
    return (a - b + 180) % 360 - 180


def shrink_boxes(obstacles, d=VIS_SHRINK):
    """시야 계산용: 한 변 3 m 이상(바위·집)은 각 변 d씩 줄임"""
    out = []
    for o in obstacles:
        if min(o.x_max - o.x_min, o.z_max - o.z_min) >= 3.0:
            out.append(Obstacle(o.name, o.x_min + d, o.x_max - d, o.z_min + d, o.z_max - d))
        else:
            out.append(o)
    return out


# ============================================================
# 1) 시야 지도: 적 자리에서 1 m 칸마다 보이나 (장애물 + 지형), 한 번에 계산
# ============================================================
class VisField:
    def __init__(
        self, enemy, obstacles, terrain=None, size=300, res=VIS_RES, rng=ENEMY_RANGE, window=None
    ):
        t0 = time.perf_counter()
        T = terrain or get_terrain()
        self.enemy, self.res, self.n = enemy, res, int(size / res)
        # 계산할 칸 범위: 전체 또는 창(window = (x, z, 반경)) 안만 (39-5)
        if window is None:
            self.lo, self.hi = (0, 0), (self.n, self.n)
        else:
            wx, wz, wr = window
            self.lo = (max(0, int((wx - wr) / res)), max(0, int((wz - wr) / res)))
            self.hi = (min(self.n, int((wx + wr) / res) + 1), min(self.n, int((wz + wr) / res) + 1))
        (i0, j0), (i1, j1) = self.lo, self.hi
        X, Z = np.meshgrid(
            (np.arange(i0, i1) + 0.5) * res, (np.arange(j0, j1) + 0.5) * res, indexing="ij"
        )  # [ix, iz]
        ex, ez = enemy
        dx, dz = X - ex, Z - ez
        dist = np.hypot(dx, dz)
        vis = dist <= rng
        # (1) 장애물 가림 (평면): 적 -> 칸 중심 선분이 상자를 지나면 가림 (slab 방법, 상자마다 한 번에)
        boxes = shrink_boxes(obstacles)
        with np.errstate(divide="ignore", invalid="ignore"):
            ix = np.where(np.abs(dx) < 1e-9, 1e-9, dx)
            iz = np.where(np.abs(dz) < 1e-9, 1e-9, dz)
            for o in boxes:
                tx1, tx2 = (o.x_min - ex) / ix, (o.x_max - ex) / ix
                tz1, tz2 = (o.z_min - ez) / iz, (o.z_max - ez) / iz
                tin = np.maximum(np.minimum(tx1, tx2), np.minimum(tz1, tz2))
                tout = np.minimum(np.maximum(tx1, tx2), np.maximum(tz1, tz2))
                vis &= ~((tin < tout) & (tout > 0.0) & (tin < 1.0))
        vis_obs_win = vis.copy()
        # (2) 지형 가림 (3D): 적 눈 -> 칸의 윗몸 직선 위 32곳의 땅 높이가 시선보다 높으면 가림
        ye = T.height(ex, ez) + EYE_H
        yt = T.heights(X.ravel(), Z.ravel()).reshape(X.shape) + TARGET_H
        ok = np.ones_like(vis)
        for f in np.linspace(0.03, 0.97, 32):
            hx, hz = ex + dx * f, ez + dz * f
            ground = T.heights(hx.ravel(), hz.ravel()).reshape(X.shape)
            ok &= ground < ye + (yt - ye) * f
        # 전체 크기 배열에 넣기: 창 밖은 '보임' (모르는 곳 = 위험)
        self.vis = np.ones((self.n, self.n), dtype=bool)
        self.vis[i0:i1, j0:j1] = vis & ok
        self.vis_obs = np.ones((self.n, self.n), dtype=bool)
        self.vis_obs[i0:i1, j0:j1] = vis_obs_win
        self.ms = (time.perf_counter() - t0) * 1000

    def _idx(self, p):
        i = min(max(int(p[0] / self.res), 0), self.n - 1)
        j = min(max(int(p[1] / self.res), 0), self.n - 1)
        return i, j

    def visible(self, p):
        return bool(self.vis[self._idx(p)])

    def _side(self, p):
        """적 방향에 수직인 단위 벡터 (전차 폭 방향)"""
        b = math.radians(_bearing(self.enemy, p))
        return math.cos(b), -math.sin(b)

    def hidden3(self, p, spread=SPREAD):
        """
        숨음 = 3점(중심, 좌우 spread) + 그 사이 1 m 간격 점까지 모두 안 보임 (전차 폭 전체, 9점)
          (셀36-7 P1: 나무 사이 틈으로 폭 1 m짜리 '시선 줄'이 여러 개 지나감 -> 3점 사이로 빠져서 '숨음'으로 잘못 볼 수 있음)
          3점이 포함되니 이걸 통과하면 M3 성공 기준(3점 숨음)도 통과
        """
        sx, sz = self._side(p)
        for k in (0.0, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0, spread, -spread):
            if self.visible((p[0] + sx * k, p[1] + sz * k)):
                return False
        return True

    def visible_pad(self, p, pad=1.0):
        """중심이나 폭 방향 ±pad 가 보이면 True (숨은 뒤 이동 길 검사: 실제 전차는 경로에서 1 m 안팎 벗어남)"""
        sx, sz = self._side(p)
        return (
            self.visible(p)
            or self.visible((p[0] + sx * pad, p[1] + sz * pad))
            or self.visible((p[0] - sx * pad, p[1] - sz * pad))
        )


def line_visible(enemy, p, boxes, terrain=None):
    """
    적 -> p 한 번만 시야 검사 (VisField 한 칸과 같은 기준: 줄인 상자 평면 가림 + 지형 32곳)
      boxes 는 shrink_boxes() 한 것을 넘김 (매번 줄이지 않게)
      적이 달리는 동안 매 틱 씀 (칸 지도는 적이 서 있어야 의미가 있음, 39-5)
      p는 1 m 칸 가운데로 맞춰서 봄 -> 같은 적 자리면 VisField.visible()과 답이 같음
        (안 맞추면 경계에서 '선은 보임 / 칸은 안 보임'이 갈려, 발견하자마자 '이미 숨음'으로 판단하는 일이 생김)
    """
    T = terrain or get_terrain()
    ex, ez = enemy
    p = (
        (math.floor(p[0] / VIS_RES) + 0.5) * VIS_RES,
        (math.floor(p[1] / VIS_RES) + 0.5) * VIS_RES,
    )  # 칸 가운데로 (VisField와 똑같은 답)
    dx, dz = p[0] - ex, p[1] - ez
    if math.hypot(dx, dz) > ENEMY_RANGE:
        return False
    ix = dx if abs(dx) > 1e-9 else 1e-9
    iz = dz if abs(dz) > 1e-9 else 1e-9
    for o in boxes:
        tx1, tx2 = (o.x_min - ex) / ix, (o.x_max - ex) / ix
        tz1, tz2 = (o.z_min - ez) / iz, (o.z_max - ez) / iz
        tin = max(min(tx1, tx2), min(tz1, tz2))
        tout = min(max(tx1, tx2), max(tz1, tz2))
        if tin < tout and tout > 0.0 and tin < 1.0:
            return False
    ye = T.height(ex, ez) + EYE_H
    yt = T.height(p[0], p[1]) + TARGET_H
    f = np.linspace(0.03, 0.97, 32)
    ground = T.heights(ex + dx * f, ez + dz * f)
    return bool(np.all(ground < ye + (yt - ye) * f))


# ============================================================
# 2) 우리 전차 움직임 흉내
# ============================================================
@dataclass
class TankState:
    x: float
    z: float
    heading: float  # 차체 방향 (°)
    speed: float = 0.0  # 부호 있음 (+ 전진, - 후진)
    cmd: str = "STOP"  # 지금 반영 중인 명령 (W / S / STOP / A / D)


@dataclass
class Plan:
    kind: str  # "hide" / "evade" / "hold"(제자리 정지)
    reverse: bool
    waypoints: list = field(
        default_factory=list
    )  # hide: 경로점 / evade: [목표 방향으로 멀리 찍은 점]
    duration: float = HORIZON  # evade: 이 시간 뒤 정지
    label: str = ""


def _control(st, plan, wi, vf):
    """한 틱(0.55초) 명령 정하기 (sim_stage3 _follow 와 같은 규칙을 간단히)"""
    if plan.kind == "hold":  # 제자리 정지
        return "STOP", wi
    wps = plan.waypoints
    p = (st.x, st.z)
    while wi < len(wps) - 1 and math.dist(p, wps[wi]) <= WP_REACH:
        wi += 1
    tgt = wps[wi]
    ref = (st.heading + 180.0) % 360 if plan.reverse else st.heading
    err = _adiff(_bearing(p, tgt), ref)
    tol = TURN_TOL_REV if plan.reverse else TURN_TOL
    if abs(st.speed) > 1.0:
        tol = max(tol, MOVING_TOL)
    if abs(err) > tol:
        if abs(st.speed) > 0.5:
            return "STOP", wi
        return ("D" if err > 0 else "A"), wi
    want = "S" if plan.reverse else "W"
    if (want == "S" and st.speed > 0.5) or (want == "W" and st.speed < -0.5):
        return "STOP", wi  # 반대로 움직이는 중 -> 먼저 세우고 (S로는 거의 안 줄어듦)
    return want, wi


def hide_stop_now(st, plan, vf):
    """
    숨기 계획: 지금 STOP을 보내면 멈출 자리가 3점 모두 가려지나 (= 지금 브레이크를 밟을 때인가)
      - 거의 서 있으면: 지금 자리가 3점 모두 가려지면 True
      - 달리는 중이면: 지금 위치 + 제동 거리(v² / 2·30)를 진행 방향으로 본 자리 (그 앞뒤 0.75 m 포함)
    """
    if plan.kind != "hide":
        return False
    v = st.speed
    if abs(v) < 0.5:
        return vf.hidden3((st.x, st.z))
    d = (
        v * v / (2 * BRAKE_DEC)
    )  # 예상 제동 거리 (덧붙임 없이: 39-3은 ×1.1 + 0.5 m 때문에 1 m 일찍 섰음)
    h = math.radians(st.heading if v > 0 else st.heading + 180.0)

    def at(k):
        return (st.x + k * math.sin(h), st.z + k * math.cos(h))

    # (1) 예상 멈춤 자리와 그 앞뒤 0.75 m가 모두 숨는 곳 -> 지금 STOP (제동 거리가 조금 달라도 숨음)
    if all(vf.hidden3(at(k)) for k in (max(0.0, d - 0.75), d, d + 0.75)):
        return True
    # (2) 마지막 기회: 다음 틱까지 기다리면 목표를 지나쳐 버리는데 예상 멈춤 자리는 숨는 곳 -> 지금 STOP
    goal = plan.waypoints[-1]
    return vf.hidden3(at(d)) and d + abs(v) * TICK >= math.dist((st.x, st.z), goal) - 0.5


def simulate(start, plan, vf, horizon=HORIZON, first_cmd=None, wi=None):
    """
    계획대로 움직이면 어떻게 되나 -> [(t, x, z), ...], 중심 숨은 시각, 3점 숨은 시각
      - 명령은 0.55초(한 틱)마다 정하고 바로 반영 (실제 서버와 같게) / first_cmd 는 쓰지 않음 (예전 호출과 맞추려고 남겨 둠)
      - hide: 3점 숨으면 STOP 후 멈춤 / evade: duration 뒤 STOP
      - wi: 지금 향하는 경로점 번호. 하던 계획을 다시 흉내 낼 때 넘김 / None = 새 계획 (39-8)
    """
    st = TankState(start.x, start.z, start.heading, start.speed, first_cmd or start.cmd)
    traj, t = [], 0.0
    wi = min(1 if wi is None else wi, len(plan.waypoints) - 1)
    t_hid, t_hid3, next_tick, stopped_for_good = None, None, 0.0, False
    while t <= horizon + 1e-9:
        p = (st.x, st.z)
        traj.append((t, st.x, st.z))
        if not vf.visible(p):
            if t_hid is None:
                t_hid = t
        elif t_hid is not None:  # 숨었다가 다시 보임 (예: 빨리 달려 그림자를 지나침)
            t_hid, t_hid3 = None, None  #  -> '마지막으로 숨어서 끝까지 숨은 시각'만 인정
        if (
            t_hid is not None and t_hid3 is None and vf.hidden3(p)
        ):  # 중심이 가려진 뒤에만 3점 검사 (빠르게)
            t_hid3 = t
        if (
            stopped_for_good and abs(st.speed) < 0.3
        ):  # 멈춤 -> 더 볼 것 없음 (숨었는지는 t_hid로 판정)
            break
        if t >= next_tick - 1e-9:  # 틱: 명령 정하기 (바로 반영)
            if not stopped_for_good and hide_stop_now(
                st, plan, vf
            ):  # 틱마다만 '지금 브레이크?' 결정 (실제 서버와 같게)
                stopped_for_good = True
            if (
                stopped_for_good
                or plan.kind == "hold"
                or (plan.kind == "evade" and t >= plan.duration)
            ):
                st.cmd = "STOP"
            else:
                st.cmd, wi = _control(st, plan, wi, vf)
            next_tick += TICK
        # 물리 한 걸음
        v_old = st.speed
        if st.cmd == "W":
            st.speed = (
                min(FWD_MAX, st.speed + FWD_ACC * DT)
                if st.speed >= 0
                else min(0.0, st.speed + COAST_DEC * DT)
            )
        elif st.cmd == "S":
            st.speed = (
                max(-REV_MAX, st.speed - REV_ACC * DT)
                if st.speed <= 0
                else max(0.0, st.speed - COAST_DEC * DT)
            )
        else:
            st.speed = (
                max(0.0, st.speed - BRAKE_DEC * DT)
                if st.speed > 0
                else min(0.0, st.speed + BRAKE_DEC * DT)
            )
            if st.cmd in ("A", "D") and abs(st.speed) < 0.5:
                st.heading = (st.heading + (TURN_RATE if st.cmd == "D" else -TURN_RATE) * DT) % 360
        h = math.radians(st.heading)
        vm = (
            v_old + st.speed
        ) / 2  # 이 0.1초의 평균 속도로 이동 (새 속도로만 옮기면 제동 거리가 30% 짧게 나옴)
        nx, nz = st.x + vm * DT * math.sin(h), st.z + vm * DT * math.cos(h)
        hard = getattr(vf, "hard", None)
        if (
            hard is None or not _hard_at(hard, nx, nz) or _hard_at(hard, st.x, st.z)
        ):  # 몸통이 장애물에 닿는 칸으로 들어가면 멈춤 (39-6)
            st.x, st.z = nx, nz
        else:
            st.speed = 0.0  # 막힌 칸이면 멈춤 (충돌)
        t += DT
    # 끝난 자리도 앞뒤 0.75 m까지 숨는 곳이어야 인정 (실제 제동 거리는 흉내보다 1 m 안팎 달라짐 -> 좁은 띠 끝에 서는 계획은 탈락)
    h = math.radians(st.heading)
    if (
        plan.kind in ("hide", "hold")
        and t_hid is not None
        and not all(
            vf.hidden3((st.x + k * math.sin(h), st.z + k * math.cos(h))) for k in (-0.75, 0.0, 0.75)
        )
    ):
        t_hid = None
    return traj, t_hid, t_hid3


# ============================================================
# 3) 적 포신이 쫓아오는 흉내
# ============================================================
@dataclass
class EnemyState:
    x: float
    z: float
    yaw: float  # 지금 포신 좌우
    pitch: float  # 지금 포신 위아래 (땅 기준)
    t_seen_ago: float = None  # 우리를 본 지 몇 초 지났나 (None = 아직 못 봄)


def enemy_chase(traj, enemy, vf, terrain=None):
    """
    적 포신이 우리 궤적을 쫓아 '좌우 ±1°, 위아래 ±1.5° + 보임'이 되는 첫 시각 (= 발사) / 없으면 None
      - 아직 못 봤으면 처음 보이는 순간부터 반응 0.5 + 명령 지연 0.55 뒤 회전 시작
    """
    T = terrain or get_terrain()
    ep = (enemy.x, enemy.z)
    yaw, pitch = enemy.yaw, enemy.pitch
    lim_cache = vf.__dict__.setdefault("_lim_cache", {})  # 방향(1°)별 포신 한계는 한 번만 계산
    t_start = None if enemy.t_seen_ago is None else max(0.0, E_REACT + TICK - enemy.t_seen_ago)
    for t, x, z in traj:
        p = (x, z)
        vis = vf.visible(p)
        if t_start is None:
            if not vis:
                continue
            t_start = t + E_REACT + TICK
        if t < t_start:
            continue
        brg = _bearing(ep, p)
        need = T.need_pitch(ep, p)
        key = int(brg)
        if key not in lim_cache:
            lim_cache[key] = T.pitch_limits(ep[0], ep[1], key + 0.5)
        lo, hi = lim_cache[key]
        goal_p = min(hi, max(lo, need))
        ey = _adiff(brg, yaw)
        yaw = (yaw + max(-E_YAW_RATE * DT, min(E_YAW_RATE * DT, ey))) % 360
        dp = goal_p - pitch
        pitch += max(-E_PITCH_DOWN * DT, min(E_PITCH_UP * DT, dp))
        if (
            vis
            and lo <= need <= hi
            and abs(_adiff(brg, yaw)) <= E_YAW_TOL
            and abs(need - pitch) <= E_PITCH_TOL
        ):
            return t
    return None


# ============================================================
# 4) 후보 만들기 + 고르기
# ============================================================
@dataclass
class Choice:
    plan: Plan
    t_hidden: float  # 중심이 가려지는 시각 (None = 못 숨음)
    t_hidden3: float  # 3점 모두 가려지는 시각
    t_fire: float  # 적 조준 완료(발사) 시각 (None = 흉내 시간 안엔 못 쏨)
    ok: bool  # 적이 쏘기 전에 중심이 가려지나
    margin: float  # 여유 (초) = 적 발사 - 숨음 (hide) / 적 발사 시각 (evade)
    end: tuple = None  # 흉내가 끝난 자리 (회피 후보끼리 비기면 숨는 자리에 가까운 쪽)
    clean: bool = (
        True  # 흉내 궤적(중심)이 처음부터 끝까지 한 번도 안 보이나 (이미 숨은 상태에서 쓰는 조건)
    )
    clean_pad: bool = True  # 궤적의 폭 방향 ±1 m까지 한 번도 안 보이나 (더 안전한 길, 있으면 먼저)


HARD_PAD = 2.0  # 흉내 충돌 여유: 장애물 + 2 m (전차 반폭 약 1.7 m, M2 HARD_INFLATE와 같음)


def hard_grid(obstacles, size=300, pad=HARD_PAD):
    """흉내 충돌용 칸: 장애물 + pad 만 막힘 (경로 계획용 5 m 여유 칸과 따로, 39-6)"""
    hard = np.zeros((size, size), bool)
    for o in obstacles:
        hard[
            max(0, int(o.x_min - pad)) : int(o.x_max + pad) + 1,
            max(0, int(o.z_min - pad)) : int(o.z_max + pad) + 1,
        ] = True
    return hard


def _hard_at(hard, x, z):
    n = hard.shape[0]
    return hard[int(min(max(x, 0), n - 1)), int(min(max(z, 0), n - 1))]


HARD_EXIT = 3.0  # 몸통 칸 안에서 출발할 때, 이 거리 안에 빠져나와야 함 (39-7)
FREE_R = 8.0  # 출발점이 막힌 칸일 때 나갈 빈 칸을 찾는 반경 (39-7)
FREE_TRIES = 3  # 가까운 빈 칸부터 A*를 시도해 보는 수 (판단 시간 제한)


def _seg_hard_free(hard, a, b):
    """
    a->b 직선이 몸통 기준 칸(장애물 + 2 m)을 안 지나가나 (39-7)
      a가 이미 그 칸 안이면 처음 HARD_EXIT m 동안 빠져나오는 것은 허용, 한 번 나온 뒤 다시 들어가면 막힘
    """
    L = math.dist(a, b)
    n = max(1, int(math.ceil(L / 0.25)))
    leaving = bool(_hard_at(hard, a[0], a[1]))
    for k in range(n + 1):
        f = k / n
        if not _hard_at(hard, a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f):
            leaving = False
        elif not leaving or L * f > HARD_EXIT:
            return False
    return not leaving


class DuelPlanner:
    """적 자리·장애물이 정해지면 만들고, 매 판단마다 decide() 호출"""

    def __init__(self, enemy_pos, obstacles, grid=None, map_size=300, window=None):
        """window = (x, z, 반경): 그 안만 준비 (적이 발견 순간에 자리가 정해질 때 빠르게, 39-5)"""
        t0 = time.perf_counter()
        self.T = get_terrain()
        self.grid = grid or build_grid(MapData("duel", map_size, (0, 0), (0, 0), obstacles))
        self.vf = VisField(enemy_pos, obstacles, self.T, map_size, window=window)
        self.vf.grid = self.grid
        self.vf.hard = hard_grid(
            obstacles, map_size
        )  # 39-6: 흉내 충돌은 실제 몸통 기준 (계획용 5 m 여유 칸 아님)
        self.enemy_pos = enemy_pos
        free = np.zeros_like(self.vf.vis)
        (i0, j0), (i1, j1) = self.vf.lo, self.vf.hi
        for i in range(i0, i1):  # 막힌 칸 표시 (숨는 자리 후보에서 뺌, 창 안만)
            for j in range(j0, j1):
                free[i, j] = not self.grid.is_blocked_cell(
                    self.grid.to_cell(((i + 0.5) * VIS_RES, (j + 0.5) * VIS_RES))
                )
        self.free = free
        self.build_ms = (time.perf_counter() - t0) * 1000

    def _deep(self, p):
        """깊은 숨는 자리: p와 앞뒤좌우 DEEP m가 모두 3점 숨음 (조금 지나치거나 못 미쳐도 숨음)"""
        vf = self.vf
        return all(
            vf.hidden3((p[0] + a, p[1] + b))
            for a, b in ((DEEP, 0), (-DEEP, 0), (0, DEEP), (0, -DEEP))
        )

    def hide_spots(self, pos):
        """pos 근처 '3점 모두 안 보이는 빈 칸' 중 HIDE_K개 (서로 HIDE_SEP 이상), 깊은 자리 먼저 -> 가까운 순"""
        vf, r = self.vf, HIDE_RADIUS
        i0, j0 = vf._idx(pos)
        k = int(r / VIS_RES)
        cand = []
        for i in range(max(0, i0 - k), min(vf.n, i0 + k + 1), 2):  # 2 m 간격으로 훑기 (빠르게)
            for j in range(max(0, j0 - k), min(vf.n, j0 + k + 1), 2):
                if vf.vis[i, j] or not self.free[i, j]:
                    continue
                p = ((i + 0.5) * VIS_RES, (j + 0.5) * VIS_RES)
                d = math.dist(pos, p)
                if d <= r and vf.hidden3(p):
                    cand.append((not self._deep(p), d, p))  # 깊은 자리(False)가 앞으로
        cand.sort()
        out = []
        for _, d, p in cand:
            if all(math.dist(p, q) >= HIDE_SEP for q in out):
                out.append(p)
            if len(out) >= HIDE_K:
                break
        return out

    def _path(self, a, b):
        """a -> b 경로점: 직선이 비어 있으면 직선, 아니면 A* (느리니까 필요할 때만)"""
        if seg_free(self.grid, a, b) or _seg_hard_free(
            self.vf.hard, a, b
        ):  # 5 m 여유가 없어도 몸통이 지나가면 직선 (39-7)
            return [a, b]
        r = astar(self.grid, a, b)
        if r.found:
            return smooth_path(self.grid, r.cells, a, b)
        if not self.grid.is_blocked_pos(a):
            return None
        for c in self._exits(a)[
            :FREE_TRIES
        ]:  # 출발점이 막힌 칸: 가까운 빈 칸으로 나간 뒤 A* (39-7)
            r = astar(self.grid, c, b)
            if r.found:
                return [a] + smooth_path(self.grid, r.cells, c, b)
        return None

    def _exits(self, a):
        """a에서 몸통 기준으로 곧장 나갈 수 있는 빈 칸들, 가까운 순 (숨는 자리 8곳이 같은 a를 쓰니 마지막 결과는 기억, 39-7)"""
        if getattr(self, "_exit_key", None) == a:
            return self._exit_val
        g = self.grid
        ci, cj = g.to_cell(a)
        k = int(math.ceil(FREE_R / g.cell))
        cand = []
        for i in range(ci - k, ci + k + 1):
            for j in range(cj - k, cj + k + 1):
                if g.is_blocked_cell((i, j)):
                    continue
                q = g.to_pos((i, j))
                d = math.dist(a, q)
                if d <= FREE_R:
                    cand.append((d, q))
        out = []
        for _, q in sorted(cand):
            if _seg_hard_free(self.vf.hard, a, q):
                out.append(q)
                if len(out) >= FREE_TRIES:
                    break
        self._exit_key, self._exit_val = a, out
        return out

    def decide(self, st, enemy, first_cmd=None):
        """
        지금 상태(st: 우리, enemy: 적 포신)에서 할 일 고르기 -> (최선 Choice, 전체 후보 목록, 걸린 ms)
          first_cmd: 이번 틱에 이미 보낸 명령 (예: 발견 틱의 STOP) -> 다음 틱부터 계획 반영
        """
        t0 = time.perf_counter()
        pos = (st.x, st.z)
        results = []
        spots = self.hide_spots(pos)
        if not self.vf.visible(pos):  # 이미 숨은 상태 (중심 안 보임): 다시 보이는 계획은 안 씀
            return self._decide_hidden(st, enemy, pos, spots, first_cmd, t0)
        for spot in spots:  # 숨기 후보: 자리마다 전진 / 후진
            wps = self._path(pos, spot)
            if not wps:
                continue
            for rev in (False, True):
                plan = Plan(
                    "hide",
                    rev,
                    wps,
                    label=f"숨기 ({spot[0]:.0f},{spot[1]:.0f}) {'후진' if rev else '전진'}",
                )
                results.append(self._eval(st, enemy, plan, first_cmd))
        if any(c.ok for c in results):  # 숨을 수 있으면 회피는 계산 안 함 (빠르게)
            best = max((c for c in results if c.ok), key=lambda c: (c.margin, -(c.t_hidden3 or 99)))
            return best, results, (time.perf_counter() - t0) * 1000
        for k in range(EVADE_DIRS):  # 회피 후보: 8방향 × 전진/후진
            az = k * 360.0 / EVADE_DIRS
            far = (
                pos[0] + 60 * math.sin(math.radians(az)),
                pos[1] + 60 * math.cos(math.radians(az)),
            )
            for rev in (False, True):
                plan = Plan(
                    "evade",
                    rev,
                    [pos, far],
                    EVADE_SEC,
                    label=f"회피 {az:3.0f}° {'후진' if rev else '전진'}",
                )
                results.append(self._eval(st, enemy, plan, first_cmd))
        hides = [c for c in results if c.plan.kind == "hide" and c.ok]
        if hides:  # (회피 중에 숨어지는 경우 포함)
            best = max(hides, key=lambda c: (c.margin, -(c.t_hidden3 or 99)))
        else:  # 2순위: 적 조준이 가장 늦어지는 회피기동
            #   적 발사 시각이 같으면(0.1초 단위) 끝난 자리가 숨는 자리에 더 가까운 쪽 -> 다음 판단에서 숨기 쉬움
            #   그다음 차체를 안 돌려도 되는 것 (돌리는 데 1초 넘게 걸림, 셀36-8 P1)
            evades = [c for c in results if c.plan.kind == "evade"]

            def near(c):
                return min((math.dist(c.end, q) for q in spots), default=0.0)

            best = max(
                evades,
                key=lambda c: (
                    c.ok,
                    round(c.t_fire, 1) if c.t_fire is not None else 99.0,
                    not self._needs_turn(st, c.plan),
                    -near(c),
                ),
            )
        return best, results, (time.perf_counter() - t0) * 1000

    @staticmethod
    def _needs_turn(st, plan):
        """이 계획을 하려면 차체를 45° 넘게 돌려야 하나 (후진이면 차체 뒤쪽 기준)"""
        tgt = plan.waypoints[1] if len(plan.waypoints) > 1 else plan.waypoints[0]
        ref = (st.heading + 180.0) % 360 if plan.reverse else st.heading
        return abs(_adiff(_bearing((st.x, st.z), tgt), ref)) > 45.0

    def commit(self, st, enemy, cur, best, first_cmd=None, wi=None):
        """
        하던 숨기 계획(cur)을 계속할지 -> (고를 Choice, 바꾼 이유 문자열 또는 None)
          - 하던 계획을 다시 흉내 -> 여유가 -COMMIT_SLACK 보다 나쁘지 않으면 계속
            단, 새 계획이 '가능'이고 여유가 KEEP_MARGIN 넘게 좋으면 바꿈
          - 하던 계획이 그보다 나쁘면 새 계획 (이유를 남김)
        """
        again = self._eval(st, enemy, cur.plan, first_cmd, wi)  # 하던 경로점부터 (39-8)
        if again.t_hidden is None:
            return best, "하던 계획으로는 숨는 자리에 못 섬"
        if best.ok and best.margin > again.margin + KEEP_MARGIN:
            return best, f"새 계획 여유 {best.margin:+.1f}초 > 하던 계획 {again.margin:+.1f}초"
        if again.margin >= -COMMIT_SLACK:
            return again, None
        return best, f"하던 계획 여유 {again.margin:+.1f}초 (기준 -{COMMIT_SLACK}초보다 나쁨)"

    def _decide_hidden(self, st, enemy, pos, spots, first_cmd, t0):
        """
        이미 숨은 상태 (셀36-7 P1 실패: 숨은 뒤 더 좋은 자리로 옮기다 그림자를 벗어나 맞음)
          - 지금 자리가 3점 숨음 -> 제자리 정지
          - 아니면 '중심이 한 번도 안 보이고' 폭 전체가 숨는 자리에 서는 숨기 계획 중
            폭 ±1 m까지 안 보이는 길 먼저, 그다음 가장 빨리 숨는 것
          - 그런 계획이 없으면 제자리 정지 (중심이라도 숨어 있는 게 보이는 길로 나가는 것보다 나음)
        """
        hold = self._eval(st, enemy, Plan("hold", False, [pos], label="제자리 정지"), first_cmd)
        results = [hold]
        if not self.vf.hidden3(pos):
            for spot in spots:
                wps = self._path(pos, spot)
                if not wps:
                    continue
                for rev in (False, True):
                    plan = Plan(
                        "hide",
                        rev,
                        wps,
                        label=f"숨기 ({spot[0]:.0f},{spot[1]:.0f}) {'후진' if rev else '전진'}",
                    )
                    results.append(self._eval(st, enemy, plan, first_cmd))
        good = [c for c in results if c.plan.kind == "hide" and c.ok and c.clean]
        #   폭 ±1 m까지 안 보이는 길 먼저 -> 그다음 빨리 폭 전체가 숨는 것
        #   그다음 차체를 안 돌려도 되는 것 (숨은 뒤 돌리다 시간 쓰는 것 방지, 36-9 P2)
        best = (
            min(
                good,
                key=lambda c: (
                    not c.clean_pad,
                    self._needs_turn(st, c.plan),
                    c.t_hidden3 if c.t_hidden3 is not None else 99.0,
                ),
            )
            if good
            else hold
        )
        return best, results, (time.perf_counter() - t0) * 1000

    def _eval(self, st, enemy, plan, first_cmd, wi=None):
        traj, t_hid, t_hid3 = simulate(st, plan, self.vf, first_cmd=first_cmd, wi=wi)
        t_fire = enemy_chase(traj, enemy, self.vf, self.T)
        clean = not any(self.vf.visible((x, z)) for _, x, z in traj)
        clean_pad = clean and not any(self.vf.visible_pad((x, z), CLEAN_PAD) for _, x, z in traj)
        ok = t_hid is not None and (t_fire is None or t_hid < t_fire)
        if plan.kind == "hide":
            margin = (t_fire if t_fire is not None else HORIZON) - (
                t_hid if t_hid is not None else HORIZON
            )
        else:
            margin = t_fire if t_fire is not None else HORIZON
        return Choice(
            plan, t_hid, t_hid3, t_fire, ok, margin, (traj[-1][1], traj[-1][2]), clean, clean_pad
        )


# ============================================================
# 자체 시험 도우미: .map 파일 -> 장애물 상자 (근거리 맵 실측 크기)
# ============================================================
PREFAB_SIZE = {
    "Rock002": (5.0, 4.0),
    "Tree003": (1.5, 1.3),
    "Tree001": (1.0, 1.0),
}  # (x폭, z폭) 회전 0° 기준 (실측)


def boxes_from_map(map_path):
    m = json.loads(Path(map_path).read_text(encoding="utf-8"))
    out = []
    for o in m["obstacles"]:
        kind = re.sub(r"_\d+$", "", o["prefabName"])
        if kind not in PREFAB_SIZE:
            continue
        w, d = PREFAB_SIZE[kind]
        r = o["rotation"]
        yaw = math.degrees(2 * math.atan2(r["y"], r["w"])) % 180
        if 45 < yaw < 135:  # 90° 돌린 건 폭이 바뀜 (Tree003은 측정값이 이미 90° 기준)
            w, d = (w, d) if kind.startswith("Tree") else (d, w)
        p = o["position"]
        out.append(
            Obstacle(
                o["prefabName"], p["x"] - w / 2, p["x"] + w / 2, p["z"] - d / 2, p["z"] + d / 2
            )
        )
    return out


def _table(results, best, top=8, show_clean=False):
    rows = sorted(results, key=lambda c: (not c.ok, -(c.margin)))[:top]
    for c in rows:

        def f(v):
            return "  -  " if v is None else f"{v:5.2f}"

        mark = ("  <- 선택" if c is best else "") + (
            ""
            if not show_clean
            else ""
            if c.clean_pad
            else "  (궤적 ±1 m가 보임)"
            if c.clean
            else "  (궤적이 보임)"
        )
        print(
            f"     {c.plan.label:28s} 숨음 {f(c.t_hidden)} / 3점 {f(c.t_hidden3)} / 적 발사 {f(c.t_fire)} / "
            f"{'가능' if c.ok else '불가'} 여유 {c.margin:+5.2f}{mark}"
        )


if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.terrain import ROOT

    print("[결투 미리 돌려보기 자체 시험]")
    mp = next(iter((ROOT / "data" / "maps").rglob("near_map.map")), None)
    if mp is None:
        raise SystemExit("data/maps 아래에 near_map.map 이 필요함 (장애물 위치)")
    obs = boxes_from_map(mp)
    enemy_pos = (200.0, 90.0)
    D = DuelPlanner(enemy_pos, obs)
    print(
        f"1) 준비 (적 자리 정해지면 한 번): 장애물 {len(obs)}개 / 시야 지도 {D.vf.ms:.0f} ms / 전체 {D.build_ms:.0f} ms"
    )
    print(
        f"   보이는 칸 {D.vf.vis.mean() * 100:.1f}% (장애물만 봤을 때 {D.vf.vis_obs.mean() * 100:.1f}%, 지형이 더 가린 만큼 줄어듦)"
    )

    # 2) 셀36-5 배치 C 실제 상황: (120, 25.4)에서 발견, 북쪽으로 7.6 속도, 적 포신 119.6° / -0.1°, 방금 봄
    us = TankState(120.0, 25.4, 0.0, 7.6, "W")
    en = EnemyState(enemy_pos[0], enemy_pos[1], 119.6, -0.1, t_seen_ago=0.0)
    best, res, ms = D.decide(us, en, first_cmd="STOP")
    print(
        f"2) 배치 C 재현 (적 포신 120°, 실제 시험: 적이 3.75초에 발사 / 우리는 4.4초에 숨음) -> 판단 {ms:.0f} ms"
    )
    _table(res, best)
    print(f"   -> 선택: {best.plan.label} / {'쏘기 전에 숨음' if best.ok else '못 숨음'}")

    # 3) 더 불리하게: 적 포신이 이미 우리 쪽 가까이(220°) -> 숨을 시간이 없음 -> 회피를 골라야 함
    en2 = EnemyState(enemy_pos[0], enemy_pos[1], 220.0, 0.5, t_seen_ago=0.0)
    best2, res2, ms2 = D.decide(us, en2, first_cmd="STOP")
    print(f"3) 적 포신 220° (조준까지 약 1.3초, 숨을 시간 없음) -> 판단 {ms2:.0f} ms")
    _table(res2, best2)
    print(f"   -> 선택: {best2.plan.label} ({'숨기' if best2.plan.kind == 'hide' else '회피'})")

    # 4) 적 포신 방향별로 어디까지 숨을 수 있나 (배치 설계용)
    print("4) 적 처음 포신 방향별 결과 (우리: (120,25.4)에서 북쪽으로 7.6으로 달리다 발견)")
    for yaw in (120, 150, 180, 200, 205, 210, 220):
        b, _, m = D.decide(
            us, EnemyState(enemy_pos[0], enemy_pos[1], yaw, -0.1, 0.0), first_cmd="STOP"
        )

        def f(v):
            return "  -  " if v is None else f"{v:4.1f}초"

        print(
            f"     적 포신 {yaw:3d}° -> {b.plan.label:24s} 숨음 {f(b.t_hidden)} / 적 발사 {f(b.t_fire)} "
            f"-> {'성공' if b.ok else '실패'} ({m:.0f} ms)"
        )

    # 5) 셀36-7 P1 실제 실패 재현: 14.7초 (120, 58.7)에서 중심만 숨음, 속도 4.8 북쪽, 적은 거의 조준 끝 (본 지 3.2초)
    us5 = TankState(120.0, 58.7, 0.0, 4.8, "W")
    en5 = EnemyState(enemy_pos[0], enemy_pos[1], 245.0, 0.9, t_seen_ago=3.2)
    best5, res5, ms5 = D.decide(us5, en5)
    print(f"5) 36-7 P1 실패 자리 재현 (중심만 숨음, 적 조준 거의 끝) -> 판단 {ms5:.0f} ms")
    _table(res5, best5, show_clean=True)
    print(
        f"   -> 선택: {best5.plan.label} / 궤적이 한 번도 안 보임: {best5.clean} (±1 m까지: {best5.clean_pad})"
    )

    assert ms < 200 and ms2 < 200 and ms5 < 200, "판단이 너무 느림"
    assert best5.clean, "이미 숨은 상태에서 다시 보이는 계획을 고름"
    assert best2.plan.kind == "evade" or best2.ok

    # 6) 셀36-8 P1 실제 상황: 11.6초 (120, 30.4) 속도 9에서 후진 숨기 -> 12.9초 (120, 32) 후진 시작 직후 다시 판단
    us6 = TankState(120.0, 30.4, 0.0, 9.0, "W")
    en6 = EnemyState(enemy_pos[0], enemy_pos[1], 119.0, -0.1, t_seen_ago=0.0)
    first, _, _ = D.decide(us6, en6)
    us6b = TankState(120.0, 32.0, 0.0, -0.6, "S")
    en6b = EnemyState(enemy_pos[0], enemy_pos[1], 125.0, 0.1, t_seen_ago=1.3)
    new, _, _ = D.decide(us6b, en6b)
    keep, why = D.commit(us6b, en6b, first, new)
    print(
        f"6) 36-8 P1 재현: 처음 {first.plan.label} -> 1.3초 뒤 새 판단 {new.plan.label} -> 결정: {keep.plan.label}"
        f" ({'계속' if why is None else '바꿈: ' + why})"
    )
    assert keep.plan.kind == "hide", "예측 오차 안의 차이로 숨기 계획을 버림"

    # 7) 창(우리 근처 60 m)만 준비: 시간과 결과가 전체 준비와 같은지 (P4: 발견 순간에 만들어야 함)
    W = DuelPlanner(enemy_pos, obs, D.grid, window=(us6.x, us6.z, 60.0))
    same = (
        W.vf.vis[W.vf.lo[0] : W.vf.hi[0], W.vf.lo[1] : W.vf.hi[1]]
        == D.vf.vis[W.vf.lo[0] : W.vf.hi[0], W.vf.lo[1] : W.vf.hi[1]]
    ).mean()
    bw, _, msw = W.decide(us6, en6)
    print(
        f"7) 창 60 m 준비: {W.build_ms:.0f} ms (전체 {D.build_ms:.0f} ms) / 창 안 시야 일치 {same * 100:.1f}% / "
        f"판단: {bw.plan.label} (전체: {first.plan.label}) {msw:.0f} ms"
    )
    boxes = shrink_boxes(obs)
    pts = [(us6.x + dx, us6.z + dz) for dx in (-20, 0, 20) for dz in (-20, 0, 20)]
    agree = sum(line_visible(enemy_pos, p, boxes) == D.vf.visible(p) for p in pts)
    print(f"   한 점 시야 검사(line_visible) vs 칸 지도: {agree}/{len(pts)} 일치")
    assert same > 0.999 and bw.plan.label == first.plan.label and agree == len(pts)

    # 8) 36-11 P2 2회차 재현 (39-6): 바위에서 4.7 m 떨어진 자리에서 발견 -> 예전엔 흉내 속 전차가 얼어붙어 '못 숨음'
    P8 = DuelPlanner((190.0, 60.0), obs, D.grid, window=(123.7, 31.6, 60.0))
    us8 = TankState(123.7, 31.6, 336.0, 2.2, "W")
    en8 = EnemyState(190.0, 60.0, 116.0, 4.3, t_seen_ago=0.0)
    b8, _, ms8 = P8.decide(us8, en8, first_cmd="STOP")
    t8 = "-" if b8.t_hidden is None else f"{b8.t_hidden:.1f}초"
    print(
        f"8) 36-11 P2 재현 (바위 4.7 m 옆): {b8.plan.label} / 숨음 {t8} / {'가능' if b8.ok else '불가'} ({ms8:.0f} ms)"
    )
    assert b8.ok and b8.t_hidden < 3.0, "바위 옆에서 흉내 속 전차가 못 움직임 (39-6 이전 문제)"

    # 9) P2 실제 실패 재현 (39-7): 바위 5 m 안 = 계획용 격자의 막힌 칸에서 발견 -> 예전엔 숨기 후보 0개, 회피만 남음
    p9 = (123.8, 31.8)
    P9 = DuelPlanner((190.0, 60.0), obs, D.grid, window=(p9[0], p9[1], 60.0))
    us9 = TankState(p9[0], p9[1], 2.0, 6.0, "W")
    en9 = EnemyState(190.0, 60.0, 117.0, 4.3, t_seen_ago=0.0)
    assert P9.grid.is_blocked_pos(p9) and P9.vf.visible(p9), "시험 전제: 막힌 칸 안 + 적에게 보임"
    b9, res9, ms9 = P9.decide(us9, en9, first_cmd="STOP")

    def f(v):
        return "-" if v is None else f"{v:.1f}초"

    print(
        f"9) P2 재현 (계획용 막힌 칸 안에서 발견): {b9.plan.label} / 숨음 {f(b9.t_hidden)} / 3점 {f(b9.t_hidden3)} / "
        f"{'가능' if b9.ok else '불가'} / 후보 {len(res9)}개 ({ms9:.0f} ms)"
    )
    assert b9.plan.kind == "hide" and b9.ok, "막힌 칸 안에서 숨기 계획이 안 나옴 (39-7 이전 문제)"
    assert ms9 < 200, "판단이 너무 느림"

    # 10) P2 실제 시험 (39-8): 중심이 숨은 틱. 경로점이 여러 개인 계획을 '하던 경로점부터' 다시 흉내 내야 계속 감
    E10 = (190.0, 60.01)
    P10 = DuelPlanner(E10, obs, D.grid, window=(123.6, 31.4, 60.0))
    first10, _, _ = P10.decide(
        TankState(123.57, 31.44, 2.0, 6.36, "W"), EnemyState(*E10, 117.22, 4.25, 0.0)
    )
    assert first10.plan.kind == "hide" and len(first10.plan.waypoints) > 2, (
        "시험 전제: 경로점 여러 개인 숨기 계획"
    )
    us10 = TankState(123.46, 28.28, 2.1, -3.65, "S")
    en10 = EnemyState(*E10, 165.26, -1.15, t_seen_ago=2.49)
    assert not P10.vf.visible((us10.x, us10.z)) and not P10.vf.hidden3((us10.x, us10.z)), (
        "시험 전제: 중심만 숨음"
    )
    old10 = P10._eval(us10, en10, first10.plan, "S")
    new10 = P10._eval(us10, en10, first10.plan, "S", wi=2)
    print(
        f"10) P2 재현 (중심 숨은 틱): {first10.plan.label} 다시 흉내 -> 1번부터 3점 {f(old10.t_hidden3)} / 2번부터 3점 {f(new10.t_hidden3)}"
    )
    assert new10.clean and new10.t_hidden3 is not None and new10.t_hidden3 < 1.5, (
        "하던 경로점부터 흉내 내지 않음 (39-8 이전 문제)"
    )
    print("[통과] 결투 자체 시험")
