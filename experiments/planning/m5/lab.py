# ============================================================
# 셀49-2: experiments/planning/m5/lab.py  (M5 케이스 실험: 시뮬레이터 없이 빠르게, 적 영역·출발·도착을 바꿔 가며)
#  - 사용자 결정 (2026-12-22): 기존 배치(적 영역 서쪽 아래)로는 적과 거의 안 마주침 -> 적 영역과 출발·도착을 옮겨 가며
#    여러 케이스를 시험하고 어느 경로로 가야 하는지 찾음. L1 에 걸리면 훨씬 나쁘게 반영
#  - 맵: 팀 공유 원거리 맵 far_map 그대로 (물체 추가·삭제 없음). Tree002·Wall002 크기는 임시 (tank_autonomy/decide/planning/m5/prefabs)
#  - 남긴 것: M5-1 실측 포탄·사거리, 위험 지도 계산(tank_autonomy/decide/planning/m5/risk: L1 포신 ±5°, L2 포탑 2초, L3 그 밖 + 시선 + 사거리)
#  - 적 (모의): 영역 안을 무작위로 돌아다님 (사용자 요청 2026-12-22: 정한 순찰길 대신, 영역을 고르게)
#      영역을 BLOCK m 칸으로 나눠, 덜 간 칸일수록 다음 목표로 자주 뽑음 (가중치 1/(1+간 횟수)^2, MIN_HOP m 보다 먼 칸만)
#      목표까지 적 전용 경로 (장애물·물·급경사·영역 밖 막음). 속도 = 19.3 x 0.6 m/s. 시드마다 다른 움직임
#      포신: 차체 기준 ±60° 안에서 1 ~ 3초마다 새 목표를 무작위로 골라 40°/s 로 돌림 (규칙 없음)
#      견제: 우리가 1초 넘게 보이면 포신을 우리 쪽으로, 놓치면 3초 더 겨눔
#  - 우리 (모의): 경로를 따라 점처럼 움직임 (꺾을 때 감속 없음). 적 정보는 안다고 가정
#      보이면 실제 위치·포신, 가려지면 마지막으로 본 값으로 엄격한 예측 (tank_autonomy/decide/planning/m5/risk.levels)
#  - 경로 방식
#      shortest : 적 영역(+PAD)만 피하는 최단경로
#      static   : 칸 비용 = 1 + STATIC_W x (그 칸을 맞힐 수 있는 적 자리 비율)  -> 출발 전 한 번
#      watch    : 적 포신을 보고 길을 바꿈 (tank_autonomy/decide/planning/m5/watcher.GunWatch, 시뮬레이터 실행과 같은 판단)
#      dynamic  : (예전 시험) REPLAN 초마다 다시 찾음. 칸 비용 = 1 + STATIC_W x 고정 위험 + (NEAR m 안 칸만) 지금 L3/L2/L1 가중 (L1 이 아주 큼)
#                 + 앞 LOOK m 에 L1 이 있고 지금 자리가 L1 이 아니면 서서 기다림 (WAIT_MAX 초까지)
#  - 실제 위험 (채점): 매 틱 적의 실제 위치·포신으로 우리 자리 단계 (L1 시간이 0 이어야 성공)
# ============================================================
import json
import math
import re
from dataclasses import dataclass, field

import numpy as np
from skimage.graph import MCP_Geometric

from tank_autonomy.decide.planning.common.terrain import ROOT
from tank_autonomy.decide.planning.common.water import water_mask
from tank_autonomy.decide.planning.m5 import prefabs as pf
from tank_autonomy.decide.planning.m5 import risk as rk
from tank_autonomy.decide.planning.m5.sight import Sight
from tank_autonomy.decide.planning.m5.watcher import GunWatch

MAP = "m5_random"  # 셀49-6: 사용자 지정 맵 (원래 far_map)
N = 300
DT = 0.25
BODY_TURN = 45.0  # 셀49-9: 실험 적 차체 회전 °/s
V_MAX = 19.3
OUR_V = 7.4  # 셀49-7: 시뮬레이터 실측 평균 (2026-12-22 18:22 실행, 417 m / 56초, 거의 내내 W). 제한 시간도 이 속도로
SLOW_V = V_MAX * 0.3  # 고정 위험 구간 안 (dynamic)
ENEMY_V = V_MAX * 0.6
OUR_INFLATE = 7.0  # 우리 경로: 장애물에서 띄움 (m). 시뮬레이터 주행 경로(tank_autonomy/decide/planning/m5/baseline.ROUTE_INFLATE)와 같게
ENEMY_INFLATE = 4.0
ENEMY_SLOPE = 25.0  # 적이 못 오르는 경사 (°)
PAD = 5.0  # 우리 경로는 적 영역 + PAD 안으로 안 들어감
GUN_HALF = 60.0
GUN_RATE = 40.0
GUN_HOLD = (1.0, 3.0)
WATCH_REACT, WATCH_HOLD = 1.0, 3.0
STATIC_W = 30.0
COST_L = {
    1: 2.0,
    2: 10.0,
    3: 1000.0,
}  # L3, L2, L1 칸 1 m 당 더하는 비용 (셀49-21: L1 300 -> 1000, L1 = 1 km 더 도는 것과 같음)
REPLAN = 0.5
NEAR = 35.0  # dynamic: 지금 위험 지도(L1~L3)는 이 거리 안 칸에만 씀 (약 3초 거리. 더 먼 칸은 도착할 때쯤 포신이 바뀜 -> 고정 위험만)
KEEP_SEC = 3.0  # dynamic: 가까운 길에 L2·L1 이 없으면 이만큼은 길을 유지
STICK = 0.3  # dynamic: 지금 길 밖 칸 1 m 당 더하는 비용
CLEAR_SEC = 1.0  # 앞에 L1 이 이만큼 없어야 기다림을 끝냄 (왔다 갔다 막기)
LOOK = 15.0
WAIT_MAX = 8.0
FINISH_R = 6.0
LIMIT = 150.0
STATUS_SEC = 5.0  # 터미널: 상태가 안 바뀌어도 이만큼마다 한 줄
BLOCK = 15.0  # 적이 고르게 다니는지 세는 칸 (m)
MIN_HOP = 30.0  # 다음 목표는 지금 자리에서 이만큼보다 먼 칸
rk.HIDE_SAMPLES = 12  # 실험 속도용 (가려졌을 때 예측 자리 24 -> 12)


@dataclass
class Case:
    name: str
    center: tuple  # 원형 적 영역 가운데
    radius: float
    enemy_start: tuple
    route: list = field(
        default_factory=list
    )  # (안 씀) 처음 스케치의 순찰 점 ②③④⑤ - 그림에 참고로만 표시
    start: tuple = (280.0, 30.0)
    finish: tuple = (10.0, 290.0)
    note: str = ""
    poly: list = None  # 셀49-19: 다각형 적 영역 (있으면 center/radius 대신 씀)

    def in_area(self, x, z, pad=0.0):
        if self.poly:
            from tank_autonomy.decide.planning.m5.world import _in_poly

            if _in_poly(self.poly, x, z):
                return True
            return pad > 0 and self.gap((x, z)) <= pad
        return math.hypot(x - self.center[0], z - self.center[1]) <= self.radius + pad

    def gap(self, p):
        best = math.inf
        for a, b in zip(self.poly, self.poly[1:] + self.poly[:1]):
            dx, dz = b[0] - a[0], b[1] - a[1]
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / (dx * dx + dz * dz)))
            best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dz))
        return best

    def mask(self, pad=0.0):
        """[ix, iz] 칸 가운데가 영역(+pad) 안인가"""
        c = np.arange(N) + 0.5
        X, Z = np.meshgrid(c, c, indexing="ij")
        if not self.poly:
            return np.hypot(X - self.center[0], Z - self.center[1]) <= self.radius + pad
        from matplotlib.path import Path

        inside = Path(self.poly).contains_points(np.c_[X.ravel(), Z.ravel()]).reshape(N, N)
        if pad > 0:
            from scipy.ndimage import distance_transform_edt

            inside = distance_transform_edt(~inside) <= pad
        return inside

    def box(self):
        if self.poly:
            xs, zs = zip(*self.poly)
            return (min(xs) - 20, max(xs) + 20, min(zs) - 20, max(zs) + 20)
        c, r = self.center, self.radius + 20
        return (c[0] - r, c[0] + r, c[1] - r, c[1] + r)


# 사용자 스케치 (2026-12-22): 적 영역 = 맵 정가운데 원, 이동경로 ① 가운데 -> ② 동쪽 -> ③ 남쪽 -> ④ 서쪽 -> 북동쪽으로 올라가 다시 ②
CASES = {
    "c1": Case(
        "c1",
        (150.0, 150.0),
        45.0,
        enemy_start=(150.0, 150.0),
        route=[(198.0, 152.0), (158.0, 100.0), (104.0, 124.0), (165.0, 195.0)],
        note="m5_random 맵, 가운데 원 r 45, 적은 영역 안을 무작위로 고르게",
    ),
    # 셀49-19 (사용자 손그림 2026-12-23): 출발 왼쪽 아래 -> 도착 오른쪽 위, 적 영역 = 오른쪽 아래 굽은 선 오른쪽
    "c2": Case(
        "c2",
        (240.0, 60.0),
        0.0,
        enemy_start=(270.0, 40.0),
        start=(27.0, 17.0),
        finish=(260.0, 285.0),
        poly=__import__(
            "tank_autonomy.decide.planning.m5.world", fromlist=["C2_POLY"]
        ).C2_POLY,  # 셀49-20: world 와 같은 값 (맵 끝 8 m 안쪽)
        note="m5_random 맵, 적 영역 = 오른쪽 아래 다각형, 출발 왼쪽 아래 -> 도착 오른쪽 위",
    ),
}


def objects(name=MAP):
    return json.loads((ROOT / "data" / "maps" / f"{name}.map").read_text(encoding="utf-8"))[
        "obstacles"
    ]


def _cells(p):
    return int(min(max(p[0], 0), N - 1)), int(min(max(p[1], 0), N - 1))


def _path(cost, a, b):
    """MCP (8방향, 대각선 √2) 최단 칸 경로 -> 점 배열 (칸 가운데)"""
    m = MCP_Geometric(cost, fully_connected=True)
    m.find_costs([_cells(a)], [_cells(b)])
    cells = m.traceback(_cells(b))
    return np.array(cells, float) + 0.5


def _length(P):
    return float(np.hypot(*np.diff(P, axis=0).T).sum()) if len(P) > 1 else 0.0


class Lab:
    def __init__(self, case, map_name=MAP):
        self.case = case
        self.objs = objects(map_name)
        self.sight = Sight(self.objs)
        self.R = rk.RiskMap(self.objs, area=case.in_area, cand_box=case.box())
        c = np.arange(N) + 0.5
        _X, _Z = np.meshgrid(c, c, indexing="ij")
        self.area = case.mask()
        boxes = [pf.box(o) for o in self.objs]
        self.free_us = self._free(boxes, OUR_INFLATE) & ~case.mask(PAD)
        gy, gx = np.gradient(self.R.H)
        steep = np.degrees(np.arctan(np.hypot(gx, gy))) > ENEMY_SLOPE
        self.free_en = self._free(boxes, ENEMY_INFLATE) & ~water_mask() & ~steep & self.area
        self.static = self._static()

    @staticmethod
    def _free(boxes, inflate):
        f = np.ones((N, N), bool)
        for b in boxes:
            f[
                max(0, int(b.x_min - inflate)) : min(N, math.ceil(b.x_max + inflate)),
                max(0, int(b.z_min - inflate)) : min(N, math.ceil(b.z_max + inflate)),
            ] = False
        f[:3, :] = f[-3:, :] = f[:, :3] = f[:, -3:] = False
        return f

    def _static(self, every=2):
        P = [tuple(q) for q in self.R.cand if self.case.in_area(*q)][::every]
        hit = np.zeros((N, N))
        for q in P:
            ok, _ = self.R._reach(q)
            hit += ok & self.R._visible(q)
        hit /= max(1, len(P))
        hit[self.area] = 0
        return hit

    def _snap(self, p, free):
        if free[_cells(p)]:
            return p
        ii, jj = np.nonzero(free)
        k = np.argmin((ii + 0.5 - p[0]) ** 2 + (jj + 0.5 - p[1]) ** 2)
        return (ii[k] + 0.5, jj[k] + 0.5)

    def _enemy_track(self, rng, need):
        """시드별 무작위 움직임: 덜 간 BLOCK 칸을 자주 목표로 -> 점 배열 (길이 need m 넘게)"""
        cost = np.where(self.free_en, 1.0, np.inf)
        ii, jj = np.nonzero(self.free_en)
        blk = (ii // BLOCK).astype(int) * 1000 + (jj // BLOCK).astype(int)
        keys = np.unique(blk)
        visits = {k: 0 for k in keys}
        cur = self._snap(self.case.enemy_start, self.free_en)
        legs, total, goals = [np.array([cur])], 0.0, []
        while total < need:
            cand = [
                k
                for k in keys
                if math.hypot((k // 1000 + 0.5) * BLOCK - cur[0], (k % 1000 + 0.5) * BLOCK - cur[1])
                >= MIN_HOP
            ]
            wgt = np.array([1.0 / (1 + visits[k]) ** 2 for k in cand])
            k = cand[rng.choice(len(cand), p=wgt / wgt.sum())]
            m = np.nonzero(blk == k)[0]
            q = m[rng.integers(len(m))]
            goal = (ii[q] + 0.5, jj[q] + 0.5)
            leg = _path(cost, cur, goal)
            for c in leg[::3]:
                kk = int(c[0] // BLOCK) * 1000 + int(c[1] // BLOCK)
                if kk in visits:
                    visits[kk] += 1
            visits[k] += 2
            legs.append(leg[1:])
            total += _length(leg)
            goals.append(goal)
            cur = goal
        return np.vstack(legs), goals, visits

    # ---- 우리 경로
    def plan(self, a, extra=None):
        cost = np.where(self.free_us, 1.0, np.inf)
        if extra is not None:
            cost = cost + extra
        a = self._snap(a, self.free_us)
        return _path(cost, a, self.case.finish)

    def level_cost(self, lv):
        e = np.zeros((N, N))
        for k, c in COST_L.items():
            e[lv == k] = c
        return e

    # ---- 터미널 설명 (사용자 요청 2026-12-22: 우리 입장에서 적이 어떤 상태였고 왜 그렇게 판단했나)
    def reach_point(self, e, q):
        """적 자리 e 에서 q 까지 포신 상하 한계(-5 ~ 10°) 안에서 닿나, 그때 포신 각"""
        sh = self.R.shell
        x = max(math.hypot(q[0] - e[0], q[1] - e[1]), 1e-3)
        dh = (self.R.T.height(*q) + rk.TARGET_H) - (self.R.T.height(*e) + sh.muzzle_h)
        a, c = sh.k * x * x, dh + sh.k * x * x
        disc = x * x - 4 * a * c
        if disc < 0:
            return False, None
        pitch = math.degrees(math.atan((x - math.sqrt(disc)) / (2 * a)))
        return rk.PITCH_MIN <= pitch <= rk.PITCH_MAX, pitch

    def face_level(self, e, body, us, los):
        """우리 자리 한 칸의 단계 (바라보는 방향 기준, 보일 때): 0 안전 / 1 L3 / 2 L2 / 3 L1"""
        ok, _ = self.reach_point(e, us)
        if not (los and ok):
            return 0
        brg = math.degrees(math.atan2(us[0] - e[0], us[1] - e[1])) % 360
        off = abs((body - brg + 180) % 360 - 180)
        return (
            3 if off <= rk.FACE_HALF else 2 if off <= rk.FACE_HALF + rk.YAW_RATE * rk.L2_SEC else 1
        )

    def describe(self, t, us, e, body, gun, vis, lv, last_seen, watching, decision):
        """셀49-6: 우리 입장 = 적이 보이면 위치·바라보는 방향(차체)만 앎 (포신 각도는 모름). 실제 포신은 [실제] 로 따로"""
        d = math.hypot(us[0] - e[0], us[1] - e[1])
        brg = math.degrees(math.atan2(us[0] - e[0], us[1] - e[1])) % 360
        face = abs((body - brg + 180) % 360 - 180)
        g_off = abs((gun - brg + 180) % 360 - 180)
        _ok, pitch = self.reach_point(e, us)
        side = (
            "우리 쪽(±60° 안)"
            if face <= rk.FACE_HALF
            else "옆"
            if face <= rk.FACE_HALF + rk.YAW_RATE * rk.L2_SEC
            else "반대쪽"
        )
        if vis:
            seen = f"적 보임 ({e[0]:.0f},{e[1]:.0f}) {d:.0f} m, 바라보는 방향이 우리 방향에서 {face:.0f}° ({side})"
        else:
            ls, _lb, lt = last_seen
            if lt < 0:
                seen = "적 아직 못 봄 (방향 모름, 시작 자리만 앎)"
            else:
                trust = "아직 믿음" if t - lt <= rk.FACE_TRUST else "방향 모름"
                seen = f"적 가려짐 {t - lt:.1f}초 ({trust}, 마지막으로 본 자리 ({ls[0]:.0f},{ls[1]:.0f}))"
        why = {
            3: "보이고 + 사거리 안 + 적이 바라보는 쪽",
            2: "보이고 + 사거리 안, 포탑 2초면 우리 쪽",
            1: "보이고 + 사거리 안, 우리는 적 뒤쪽",
        }.get(lv)
        if lv == -1:
            why, lv = "적이 2초 넘게 가려져 방향 모름 -> 지금 위험 지도 없음", 0
        elif not vis and lv > 0:
            why = (
                "가려졌지만 마지막으로 본 자리·방향에서 2초 동안 움직일 수 있는 만큼 넓혀 보면(엄격) "
                + why.split(" + ", 1)[-1]
            )
        if why is None:
            why = (
                "시선이 지형·물체에 막힘"
                if not vis
                else f"보이지만 사거리 밖 (필요 포신 {'닿지 않음' if pitch is None else f'{pitch:.1f}°'}, 한계 -5 ~ 10°)"
            )
        w = " | 실제 적 행동: 우리를 보고 포신을 돌리는 중(견제)" if watching else ""
        truth = f" | [실제] 적 ({e[0]:.0f},{e[1]:.0f}) 포신이 우리에게서 {g_off:.0f}°"
        return f"  [{t:5.1f}초] 우리 ({us[0]:.0f},{us[1]:.0f}) | {seen} | 위험 {('없음', 'L3', 'L2', 'L1')[lv] if why.startswith('적이 2초') is False else '모름'} ({why}) | 판단: {decision}{truth}{w}"

    # ---- 한 판
    def run(self, mode, seed=0, log=None):
        """log=True 면 터미널에 상태가 바뀔 때마다 + STATUS_SEC 초마다 한 줄"""
        rng = np.random.default_rng(seed)
        e_track, goals, _visits = self._enemy_track(rng, ENEMY_V * LIMIT + 50)
        e_s = np.r_[0, np.cumsum(np.hypot(*np.diff(e_track, axis=0).T))]

        def enemy_at(t):
            s = min(ENEMY_V * t, e_s[-1] - 3)
            x, z = np.interp(s, e_s, e_track[:, 0]), np.interp(s, e_s, e_track[:, 1])
            x2, z2 = np.interp(s + 2, e_s, e_track[:, 0]), np.interp(s + 2, e_s, e_track[:, 1])
            return (x, z), math.degrees(math.atan2(x2 - x, z2 - z)) % 360

        if mode == "shortest":
            path = self.plan(self.case.start)
        elif mode == "static":
            path = self.plan(self.case.start, STATIC_W * self.static)
        elif mode in ("watch", "near"):
            G = GunWatch(
                self, STATIC_W if mode == "watch" else 0.0, OUR_V, far=(mode == "watch")
            )  # 셀49-9: near = 예전 (앞 35 m 만)                 # 셀49-6: 처음 길 = 최단경로
            G.reset(self.case.start)
            path = G.path
        else:
            path = self.plan(self.case.start)
        if log:
            base = _length(self.plan(self.case.start))
            ln = _length(path)
            exp = {
                "shortest": "적 영역(+5 m)만 피하는 최단경로. 적을 봐도 길을 안 바꿈",
                "static": f"출발 전에 '맞힐 수 있는 적 자리가 많은 칸'을 피해 최단보다 {ln - base:.0f} m 더 돎. 적을 봐도 길을 안 바꿈",
                "watch": "최단경로로 출발. 적이 보이면 거리와 상관없이 남은 길 전체의 L1(바라보는 방향 ±60°+보임+사거리)을 보고 길을 바꾸거나 마지막 엄폐 칸에서 기다림",
                "near": "최단경로로 출발. 적이 바라보는 방향이 앞 35 m 길에 걸리면 길을 바꾸거나 서서 기다림 (예전)",
                "dynamic": f"처음엔 고정 위험 회피 길. {REPLAN}초마다 적 상태(보이면 실제, 가려지면 예측)로 {NEAR:.0f} m 안 칸 위험을 다시 봄",
            }[mode]
            print(f"  [길] {mode}: {ln:.0f} m - {exp}", flush=True)
        us = np.array(self.case.start, float)
        k_path, t = 0, 0.0
        log_key, log_t = None, -99.0
        gun_off, gun_goal, gun_next = 0.0, 0.0, 0.0
        seen_since, watch_last, watch_t = None, None, -99.0
        last_seen = (
            self.case.enemy_start,
            0.0,
            0.0,
        )  # 위치, 포신, 시각 (처음 보기 전 = 시작 위치를 0초에 본 것으로)
        last_body = (
            self.case.enemy_start,
            0.0,
            -99.0,
        )  # 셀49-6: 위치, 바라보는 방향(차체), 본 시각 (처음엔 모름)
        limit = 1.5 * _length(self.plan(self.case.start)) / OUR_V
        next_plan, lv, last_full = 0.0, None, 0.0
        waiting, wait_total, n_wait, clear_for = 0.0, 0.0, 0, 0.0
        rec = {
            "limit": limit,
            "goals": goals,
            "F1": 0.0,
            "L1": 0.0,
            "L2": 0.0,
            "L3": 0.0,
            "seen": 0.0,
            "t": None,
            "len": 0.0,
            "n_wait": 0,
            "wait": 0.0,
            "track": [],
            "etrack": [],
            "reasons": [],
        }
        why_prev = None
        body_s = None
        while t < LIMIT:
            e, body = enemy_at(t)
            if (
                body_s is not None
            ):  # 셀49-9: 차체는 BODY_TURN °/s 로만 돎 (예전: 꺾이는 점에서 0.25초에 167° 뒤집힘 -> 실제 전차와 다름)
                d_ = (body - body_s + 180) % 360 - 180
                body = (body_s + max(-BODY_TURN * DT, min(BODY_TURN * DT, d_))) % 360
            body_s = body
            vis = self.sight.exposed(tuple(us), e)
            # 적 포신: 무작위 목표 / 견제
            if vis:
                seen_since = t if seen_since is None else seen_since
                if t - seen_since >= WATCH_REACT:
                    watch_last, watch_t = tuple(us), t
            else:
                seen_since = None
            if watch_last is not None and t - watch_t <= WATCH_HOLD:
                want = math.degrees(math.atan2(watch_last[0] - e[0], watch_last[1] - e[1])) % 360
                gun_goal = (want - body + 180) % 360 - 180
            elif t >= gun_next:
                gun_goal, gun_next = rng.uniform(-GUN_HALF, GUN_HALF), t + rng.uniform(*GUN_HOLD)
            step = GUN_RATE * DT
            gun_off += max(-step, min(step, (gun_goal - gun_off + 180) % 360 - 180))
            gun = (body + gun_off) % 360
            # 실제 위험 (채점)
            true_lv = self.R.at(self.R.one(e, gun), tuple(us))
            if true_lv == 3:
                rec["L1"] += DT
            elif true_lv == 2:
                rec["L2"] += DT
            elif true_lv == 1:
                rec["L3"] += DT
            if (
                self.face_level(e, body, tuple(us), vis) == 3
            ):  # 셀49-9: 바라보는 방향 기준 실제 L1 (사용자 목표: 이게 0)
                rec["F1"] += DT
            if vis:
                rec["seen"] += DT
                last_seen = (e, gun, t)
                last_body = (e, body, t)
            rec["track"].append((t, us[0], us[1], true_lv, int(vis)))
            rec["etrack"].append((t, e[0], e[1], gun))
            # 도착
            if math.hypot(us[0] - self.case.finish[0], us[1] - self.case.finish[1]) <= FINISH_R:
                rec["t"] = t
                break
            if t > limit:  # 셀49-6: 제한 시간 (최단경로 시간 x 1.5) 넘으면 실패
                break
            v = OUR_V
            why = None
            if mode in ("watch", "near"):
                if t >= next_plan:
                    lv = self.R.levels_facing(
                        last_body[0], last_body[1], seen=vis, dt=0.0 if vis else t - last_body[2]
                    )
                    next_plan = t + REPLAN
                changed, wait, why = G.step(t, us, lv, DT)
                if changed:
                    path, k_path = G.path, 0
                if wait:
                    v = 0.0
                rec["n_wait"], rec["wait"], rec["replans"] = G.n_wait, G.wait_total, G.n_replan
            if mode == "dynamic":
                if t >= next_plan:
                    lv = self.R.levels(
                        last_seen[0], last_seen[1], seen=vis, dt=0.0 if vis else t - last_seen[2]
                    )
                    if t == 0.0:
                        path, k_path = self.plan(tuple(us), STATIC_W * self.static), 0
                    rest = path[k_path : k_path + int(NEAR)]
                    bad = max((self.R.at(lv, tuple(q)) for q in rest), default=0)
                    if (
                        bad >= 2 or t >= last_full + KEEP_SEC
                    ):  # 가까운 길에 L2·L1 이 생겼을 때 (또는 KEEP_SEC 마다) 만 다시 찾음
                        near = np.hypot(self.R.X - us[0], self.R.Z - us[1]) <= NEAR
                        extra = STATIC_W * self.static + near * self.level_cost(lv)
                        old = np.zeros((N, N), bool)
                        for q in path[k_path:]:
                            old[_cells(q)] = True
                        extra = extra + np.where(
                            old, 0.0, STICK
                        )  # 지금 길에서 벗어나면 조금 더 비싸게 (왔다 갔다 막기)
                        path, k_path, last_full = self.plan(tuple(us), extra), 0, t
                    next_plan = t + REPLAN
                here = self.R.at(lv, tuple(us))
                ahead = path[k_path : k_path + int(LOOK) + 1]
                l1_ahead = any(self.R.at(lv, tuple(q)) == 3 for q in ahead)
                if self.static[_cells(us)] > 0.05:
                    v = SLOW_V
                clear_for = 0.0 if l1_ahead else clear_for + DT
                if l1_ahead and here != 3 and waiting < WAIT_MAX:
                    if waiting == 0:
                        n_wait += 1
                    waiting += DT
                    wait_total += DT
                    v = 0.0
                    why = f"앞 {LOOK:.0f} m 에 L1 -> 엄폐 자리에서 기다림"
                else:
                    if clear_for >= CLEAR_SEC:
                        waiting = 0.0
                    why = (
                        "지금 자리 L1 -> 빨리 벗어남"
                        if here == 3
                        else "기다려도 L1 -> 들어감"
                        if l1_ahead
                        else f"L{4 - here} 칸 -> 비용 낮은 길"
                        if here
                        else "안전"
                    )
            if log:
                decision = why or (
                    "정한 최단경로 그대로 (위험 무시)"
                    if mode == "shortest"
                    else "출발 전 정한 우회 경로 그대로"
                )
                our_lv = (
                    self.face_level(e, body, tuple(us), self.sight.exposed(tuple(us), e))
                    if vis
                    else 0
                )
                key = (
                    vis,
                    our_lv,
                    re.sub(r"[0-9.]+", "#", decision),
                    watch_last is not None and t - watch_t <= WATCH_HOLD,
                )
                if key != log_key or t - log_t >= STATUS_SEC:
                    print(
                        self.describe(
                            t,
                            us,
                            e,
                            body,
                            gun,
                            vis,
                            our_lv,
                            (last_body[0], last_body[1], last_body[2]),
                            key[3],
                            decision,
                        ),
                        flush=True,
                    )
                    log_key, log_t = key, t
            if why != why_prev and why is not None and mode not in ("watch", "near"):
                rec["reasons"].append((round(t, 1), round(us[0]), round(us[1]), why))
                why_prev = why
            # 경로 따라 이동
            move = v * DT
            while move > 0 and k_path < len(path) - 1:
                q = path[k_path + 1]
                d = math.hypot(q[0] - us[0], q[1] - us[1])
                if d <= move:
                    us = np.array(q, float)
                    k_path += 1
                    move -= d
                    rec["len"] += d
                else:
                    us = us + (q - us) / d * move
                    rec["len"] += move
                    move = 0
            if k_path >= len(path) - 1 and move > 0:
                d = math.hypot(self.case.finish[0] - us[0], self.case.finish[1] - us[1])
                us = us + (np.array(self.case.finish) - us) / max(d, 1e-6) * min(d, move)
            t += DT
        if mode not in ("watch", "near"):
            rec["n_wait"], rec["wait"] = n_wait, wait_total
        return rec
