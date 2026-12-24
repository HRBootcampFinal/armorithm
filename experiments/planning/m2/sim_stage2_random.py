# ============================================================
# 셀22-7: experiments/planning/m2/sim_stage2_random.py  (속도 측정 안정화 + 진지 앞 제동 시점 실측 반영)
#  - M2 무작위 시험: 시뮬레이터에 놓은 장애물로 주행, Wall 2x5는 진지로 자동 변환
#  - 출발 (270, 30) -> 목적지 (30, 270), 위험 구역 중앙 (150, 150) 반경 20
#  - 위험 신호: 위험 구역 진입(자동) 또는 수동
#      수동 (위치 모름):  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger
#      수동 (위치 같이):  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger -ContentType "application/json" -Body '{"x":150,"z":150,"r":20}'
#      재출발:           Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume
#  - 관찰자 원칙: 신호 전에는 위험 정보 0 / 신호와 함께 '그 위험'의 위치만 전달됨
#      자동 신호 -> 방금 들어간 구역 1개만 앎, 수동 신호 -> 좌표를 보냈을 때만 앎 (안 보내면 구역 제외 없음)
#  - 수정 1: 위험 구역 안(반경 + 진지 반경 + 여유 2) 진지는 후보에서 제외, 구역을 못 빠져나가면 실패
#  - 수정 2: 신호가 나면 바로 STOP으로 제동하면서 진지 쪽으로 회전 (풀가속 X)
#            진지는 '제동 후 멈출 예상 지점'에서 계산, 실제로 멈추면 그 자리에서 경로만 다시 계획
#  - 수정 3: 채점(진지마다 A*)은 주행 중이 아니라 진지 도착 후에 실행 -> 제어가 끊기지 않음
#  - 수정 4: 도착 시간 = 제동 + 처음 꺾기 + 가속하며 이동 + 중간 정지회전 (checkpoint.eta_of)
#  - 수정 5: 진지/목적지 도착하면 그 틱에 바로 STOP 응답, 채점·저장은 멈추고 1.5초 뒤에 (도착 후 충돌도 기록)
#  - 수정 6: 신호를 일으킨 위험 구역만 사용 (지도에 있는 다른 구역은 모름)
#  - 수정 7: 처음 꺾기가 30° 이하인 진지는 제동하지 않고 속도 유지 (도착 시간도 그 방식으로 계산)
#  - 수정 10: 코너 감속 - 다음 코너 꺾임이 25~70°면 속도 12 이하, 70° 초과면 정지로 진입
#            '한 틱 이동 거리 + 제동 거리' 안에 코너가 들어오면 STOP (checkpoint.need_brake)
#            진지 앞은 '한 틱 더 가면 진지 중심을 3 넘게 지나칠 때' STOP (checkpoint.need_brake_arrive)
#  - 수정 11: 도착 시간은 위 규칙 그대로 틱 단위 모의 주행으로 계산 (checkpoint.eta_of) -> 제어와 계산이 같은 규칙
#  - 수정 12: 전차가 장애물에 붙어 '이탈 판정 격자'에서 막힌 칸이면 '직선 막힘' 검사는 건너뜀 (재계획 반복 방지)
#  - 수정 13: 속도 측정 안정화 - 최고속도 이상으로 튀는 값은 잘라내고(SPEED_CAP),
#            계획용 속도(speed_avg)는 최근 2틱 평균 (서버가 위치를 받는 간격이 들쭉날쭉해서 26, 31 같은 값이 찍혔음)
#  - 수정 14: STOP 정지 거리를 실측에 맞춤 (checkpoint.BRAKE_LATENCY 0.1 -> 0) -> 진지 앞에서 너무 일찍 서지 않음
#            신호 순간의 정지 예측만 '판단 계산 시간'(DECIDE_LATENCY)을 더함 (예측값은 예전과 같음)
#  - 저장: logs/M2/날짜_2_무작위시험3A_재검증_번호.csv / .png / .json
#  - 실행: python -m experiments.planning.m2.sim_stage2_random
# ============================================================
import csv
import json
import logging
import math
import time
from dataclasses import dataclass

import matplotlib

matplotlib.use("Agg")  # 서버 안에서 그림 저장만
from flask import Flask, jsonify, request
from matplotlib.patches import Circle

from tank_autonomy.decide.planning.common import viz
from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.config import MAPS_DIR, TANK_SPEED
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common.map_loader import Obstacle, load_map
from tank_autonomy.decide.planning.common.smoothing import line_free, path_length, smooth_path
from tank_autonomy.decide.planning.m2.checkpoint import (
    ACCEL,
    ARRIVE_OVERSHOOT,
    BRAKE_DECEL,
    BRAKE_LATENCY,
    CORNER_SPEED,
    CURVE_FREE_DEG,
    KEEP_DEG,
    TICK_SEC,
    TURN_RATE,
    ZONE_MARGIN,
    choose_by_straight,
    choose_fastest,
    corner_limit,
    judge_eta,
    need_brake,
    need_brake_arrive,
    oracle_eta,
    outside_zones,
    usable_checkpoints,
)
from tank_autonomy.decide.planning.m2.wall_checkpoints import checkpoints_from_walls, split_walls

# ---------------- 시험 설정 ----------------
STAGE = 2
TEST_LABEL = "무작위시험3_수동4"  # 시험 2, 3 할 때 "무작위시험2", "무작위시험3"으로 바꾸기
MAP_FILE = MAPS_DIR / "test_map_06_random.json"
USE_ZONE_SIGNAL = True
PORT = 5000
START_Y = 10.0
RED_START = (10.0, 10.0, 290.0)  # 적 전차: 북서쪽 구석 (방해 안 되게)

# 평소 주행
WP_REACH = 6.0
GOAL_REACH = 4.0
PIVOT_DEG = 25.0
STEER_MAX = 0.6
SLOW_DIST = 15.0
SHARP_TURN = 30.0
SLOW_W = 0.4

# 회피 주행 (진지로 피할 때)
ESC_PIVOT_DEG = 70.0
ESC_STEER_MAX = 1.0
ESC_SPEED_STEPS = [(20.0, 1.0), (45.0, 0.6), (70.0, 0.3)]
# [수정 10] 코너·진지 앞 감속 규칙과 TICK_SEC, BRAKE_DECEL, BRAKE_LATENCY는 tank_autonomy/decide/planning/m2/checkpoint.py에서 가져옴
#           (도착 시간 계산과 같은 값을 쓰기 위해)

# [수정 2] 신호 즉시 제동 (BRAKE_DECEL, BRAKE_LATENCY는 checkpoint.py)
BRAKE_END_SPEED = 3.0  # 속도가 이 아래로 떨어지면 제동 끝
DECIDE_LATENCY = 0.1  # [수정 14] 신호 순간: 진지 판단 계산(50~200 ms) 동안 STOP이 늦게 먹히는 시간
# [수정 13] 속도 측정
SPEED_CAP = TANK_SPEED * 1.05  # 이보다 큰 측정값은 시간 간격 오차 -> 잘라냄
BRAKE_MAX_SEC = 1.5  # 아무리 늦어도 이 시간 뒤엔 제동 끝
# [수정 5] 도착 후 정리
SETTLE_SEC = 1.5  # 도착(STOP) 후 이 시간이 지나고
SETTLE_SPEED = 0.5  # 속도가 이 아래면 채점·저장
SETTLE_MAX = 4.0  # 그래도 안 멈추면 이 시간 뒤엔 그냥 저장
# 이탈 판정
HARD_INFLATE = 2.0  # '직선이 막혔는지'는 실제 부딪힐 수 있는 거리(2)로만 판단
OFF_PATH = 6.0  # 계획 경로에서 이보다 멀어지면 이탈
REPLAN_COOLDOWN = 1.0

PIVOT_RATE = 40.0
TURN_SIGN = 1
FREE_SEARCH = 20.0

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)

SIM_OBSTACLES = []
SIM_WALLS = []
SIM_CPS = []


# ---------------- 신호로 전달되는 위험 정보 ----------------
@dataclass
class SignalZone:
    """위험 신호와 함께 전달된 위험 위치 (자동: 들어간 구역 / 수동: 보낸 좌표)"""

    id: str
    x: float
    z: float
    radius: float

    @property
    def pos(self):
        return (self.x, self.z)

    def contains(self, p):
        return math.dist(p, self.pos) <= self.radius


# ---------------- 유틸 ----------------
def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def adiff(target, cur):
    return (target - cur + 180) % 360 - 180


def passed(pos, prev_wp, wp):
    seg = (wp[0] - prev_wp[0], wp[1] - prev_wp[1])
    rel = (pos[0] - wp[0], pos[1] - wp[1])
    return seg[0] * rel[0] + seg[1] * rel[1] > 0


def seg_dist(p, a, b):
    """점 p에서 선분 a-b까지 최단 거리"""
    ax, az = b[0] - a[0], b[1] - a[1]
    L2 = ax * ax + az * az
    if L2 == 0:
        return math.dist(p, a)
    u = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * az) / L2))
    return math.dist(p, (a[0] + ax * u, a[1] + az * u))


def nearest_free(grid, pos, max_r=FREE_SEARCH):
    if not grid.is_blocked_pos(pos):
        return pos
    cx, cz = grid.to_cell(pos)
    k = int(max_r / grid.cell)
    best, best_d = None, math.inf
    for ix in range(cx - k, cx + k + 1):
        for iz in range(cz - k, cz + k + 1):
            c = (ix, iz)
            if grid.is_blocked_cell(c):
                continue
            d = math.dist(grid.to_pos(c), pos)
            if d < best_d:
                best, best_d = grid.to_pos(c), d
    return best


def esc_speed(err_abs):
    for limit, w in ESC_SPEED_STEPS:
        if err_abs <= limit:
            return w
    return 0.3


def turn_cmd(err):
    """정지 상태 회전 명령 (STOP + A/D)"""
    if abs(err) <= 3.0:
        return cmd("STOP", 1.0)
    w = min(1.0, max(0.15, abs(err) / (PIVOT_RATE * TICK_SEC)))
    return cmd("STOP", 1.0, "D" if err * TURN_SIGN > 0 else "A", w)


def cmd(ws="", ws_w=0.0, ad="", ad_w=0.0):
    return {
        "moveWS": {"command": ws, "weight": round(ws_w, 3)},
        "moveAD": {"command": ad, "weight": round(ad_w, 3)},
        "turretQE": {"command": "", "weight": 0.0},
        "turretRF": {"command": "", "weight": 0.0},
        "fire": False,
    }


# ---------------- 상태 ----------------
class State:
    def __init__(self):
        self.map = load_map(MAP_FILE)
        self.grid = None  # 안전 여유 5 격자 (경로 계획용)
        self.hard_grid = None  # 여유 2 격자 (이탈 판정용)
        self.mode = "GOAL"
        self.wps = []
        self.wp_idx = 1
        self.need_plan = True
        self.goal_wps = []
        self.offset = 0.0
        self.prev_pos = None
        self.prev_t = None
        self.speed = 0.0  # 실제 속도 추정 (unit/초): 직전 1틱 기준, 제어(제동 판단)용
        self.speed_avg = 0.0  # [수정 13] 최근 2틱 평균: 계획(정지 예측, 출발 속도)용
        self.hist = []  # 최근 (시각, 위치) 3개
        self.prev_turning = True
        self.trail = []
        self.trail_t = []
        self.collisions = []
        self.collision_t = []  # 충돌 시각 (도착 후 충돌 구분용)
        self.manual_signal = False
        self.manual_zone = None  # 수동 신호와 함께 받은 위험 위치 (없으면 None)
        self.manual_resume = False
        self.signal = None
        # 진지 선택
        self.allowed = []  # 위험 구역 밖 진지
        self.excluded = []  # 위험 구역 안이라 뺀 진지
        self.choice = None
        self.straight = None
        self.sig_ctx = None  # 채점용 (격자, 계획 시작점, 차체 방향, 후보, 속도 조건)
        self.ranking = []
        self.verdict = (None, "채점 전")
        self.evaluated = False
        self.decide_ms = 0.0
        self.oracle_ms = 0.0
        # 제동
        self.braking = False
        self.brake_t0 = None
        self.brake_sec = 0.0  # 예상 제동 시간
        self.pred_start = None  # 제동 후 멈출 예상 지점
        self.stop_actual = None  # 실제로 멈춘 지점
        self.brake_wps = []  # 멈춘 뒤 다시 계획한 경로
        self.pred_total = None  # 신호 -> 진지 예상 총 시간
        # 결과
        self.t_cp_arrive = None
        self.t_zone_exit = None
        self.max_depth = 0.0
        self.pivots_after_signal = 0
        self.corner_brakes = 0  # [수정 10] 코너·진지 앞 감속(STOP) 횟수
        self.replans = []
        self.last_replan_t = -99.0
        self.pending = None  # [수정 5] (종류, 정지 시각): 멈춘 뒤 채점·저장할 일
        self.saved = False
        self.t0 = time.time()
        self.base = None

    # ---------- 기록 ----------
    def open_log(self):
        self.base = log_base(STAGE, TEST_LABEL)
        with open(with_ext(self.base, "csv"), "w", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(
                [
                    "시간(초)",
                    "모드",
                    "x",
                    "z",
                    "차체방향",
                    "속도",
                    "경로점번호",
                    "목표x",
                    "목표z",
                    "방향오차",
                    "경로이탈거리",
                    "전후",
                    "전후세기",
                    "좌우",
                    "좌우세기",
                ]
            )
        print(f"[기록] {with_ext(self.base, 'csv').name}")

    def write_row(self, t, mode, pos, heading, target, err, off, out):
        with open(with_ext(self.base, "csv"), "a", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(
                [
                    round(t, 2),
                    mode,
                    round(pos[0], 2),
                    round(pos[1], 2),
                    round(heading, 1),
                    round(self.speed, 1),
                    self.wp_idx,
                    round(target[0], 1),
                    round(target[1], 1),
                    round(err, 1),
                    round(off, 1),
                    out["moveWS"]["command"],
                    out["moveWS"]["weight"],
                    out["moveAD"]["command"],
                    out["moveAD"]["weight"],
                ]
            )
        print(
            f"[{t:6.1f}s] {mode:5s} 위치 ({pos[0]:6.1f},{pos[1]:6.1f}) 방향 {heading:5.1f}° 속도 {self.speed:4.1f} "
            f"-> WP{self.wp_idx} 오차 {err:+6.1f}° 이탈 {off:4.1f} | {out['moveWS']['command']}"
            f"{out['moveWS']['weight']:.1f} {out['moveAD']['command']}"
        )

    # ---------- 계획 ----------
    def build(self):
        """경로 계획용 격자(여유 5)와 이탈 판정용 격자(여유 2) 만들기"""
        m = self.map
        m.obstacles = list(SIM_OBSTACLES)
        self.grid = build_grid(m)
        self.hard_grid = build_grid(m, inflate=HARD_INFLATE)

    def plan_goal(self, pos):
        self.build()
        start = nearest_free(self.grid, pos)
        if start is None:
            print("[계획] 실패: 주변에 빈 칸이 없어요")
            self.wps = []
            return
        r = astar(self.grid, start, self.map.goal)
        if not r.found:
            print(f"[계획] 실패: {r.message}")
            self.wps = []
            return
        self.wps = smooth_path(self.grid, r.cells, start, self.map.goal)
        if start != pos:
            self.wps.insert(0, pos)
        if not self.goal_wps:
            self.goal_wps = list(self.wps)
        self.wp_idx = 1
        self.need_plan = False
        print(
            f"[계획] 목적지 경로 / 장애물 {len(SIM_OBSTACLES)}개 / 경로점 {len(self.wps)}개 / "
            f"길이 {path_length(self.wps):.1f} / {r.elapsed_ms:.0f} ms"
        )

    def replan_cp(self, pos):
        """현재 위치 -> 이미 고른 진지 (진지는 바꾸지 않고 경로만 다시)"""
        cp = self.choice.checkpoint
        start = nearest_free(self.grid, pos) or pos
        r = astar(self.grid, start, cp.pos, goal_radius=cp.radius)
        if not r.found:
            print(f"[재계획] 진지 {cp.id}까지 경로 실패: {r.message}")
            return False
        self.wps = smooth_path(self.grid, r.cells, start)
        if start != pos:
            self.wps.insert(0, pos)
        self.wp_idx = 1
        return True

    def check_off_path(self, pos, t):
        """경로 이탈 감지 -> 같은 목표로 다시 계획.  반환: 이탈 거리"""
        if self.grid is None or len(self.wps) < 2 or self.wp_idx >= len(self.wps):
            return 0.0
        a, b = self.wps[self.wp_idx - 1], self.wps[self.wp_idx]
        off = seg_dist(pos, a, b)
        if t - self.last_replan_t < REPLAN_COOLDOWN:
            return off
        # 실제 부딪힐 거리(여유 2) 기준으로 직선이 막혔는지
        # [수정 12] 전차가 이미 장애물에 붙어 막힌 칸이면 이 검사는 매번 실패하므로 건너뜀 (거리 이탈만 봄)
        blocked = (not self.hard_grid.is_blocked_pos(pos)) and not line_free(self.hard_grid, pos, b)
        if not blocked and off < OFF_PATH:
            return off
        reason = "직선이 장애물 통과" if blocked else f"경로에서 {off:.1f} 벗어남"
        self.last_replan_t = t
        if self.mode == "TO_CP":
            ok = self.replan_cp(pos)
        else:
            self.plan_goal(pos)
            ok = bool(self.wps)
        self.replans.append((round(t, 2), self.mode, reason))
        print(
            f"[경로 이탈 → 재계획] {t:.1f}초 / {self.mode} / {reason} / 위치 ({pos[0]:.1f}, {pos[1]:.1f}) / "
            f"{'새 경로 ' + str(len(self.wps)) + '점, 길이 ' + format(path_length(self.wps), '.1f') if ok else '실패'}"
        )
        return off

    # ---------- 위험 신호 -> 진지 ----------
    def predict_stop(self, pos, heading):
        """[수정 2] 지금 STOP하면 멈출 예상 지점 = 판단 계산 동안 이동 + 제동 거리 (막히면 거리를 반씩 줄임)"""
        v = self.speed_avg
        d = v * (BRAKE_LATENCY + DECIDE_LATENCY) + v * v / (2 * BRAKE_DECEL)
        r = math.radians(heading)
        for _ in range(4):
            if d < 1.0:
                return pos
            p = (pos[0] + math.sin(r) * d, pos[1] + math.cos(r) * d)
            if not self.grid.is_blocked_pos(p) and line_free(self.hard_grid, pos, p):
                return p
            d /= 2
        return pos

    def go_checkpoint(self, pos, t, heading, source, zone=None):
        """'위험' 신호 -> 즉시 제동 + 멈출 지점에서 '가장 빨리 도착하는' 구역 밖 벽 진지 선택"""
        self.build()
        zones = [zone] if zone else []  # [수정 6] 신호로 받은 위험만 앎
        self.allowed = outside_zones(SIM_CPS, zones, ZONE_MARGIN)  # [수정 1]
        ok_ids = {c.id for c in self.allowed}
        self.excluded = [c for c in SIM_CPS if c.id not in ok_ids]

        pred = self.predict_stop(pos, heading)
        start = nearest_free(self.grid, pred) or pred
        self.pred_start = start
        self.brake_sec = (
            2 * TICK_SEC if self.speed_avg > BRAKE_END_SPEED else 0.0
        )  # 실제로는 약 2틱 뒤 제동 끝 판정

        # [수정 7] 속도 유지 / 제동 후 회전 중 진지마다 맞는 방식으로 도착 시간 계산
        speed_kw = {
            "v0": self.speed_avg,
            "lead": math.dist(pos, start),
            "brake_sec": self.brake_sec,
        }  # [수정 13] 평균 속도
        t0 = time.perf_counter()
        ch = choose_fastest(
            self.grid, start, SIM_CPS, heading, zones=zones, **speed_kw
        )  # [수정 1][4][7]
        self.decide_ms = (time.perf_counter() - t0) * 1000
        self.signal = {"t": t, "pos": pos, "source": source, "zone": zone}
        self.choice = ch

        print(
            f"\n[⚠ 위험 신호 - {source}] {t:.1f}초 / 위치 ({pos[0]:.1f}, {pos[1]:.1f}) / "
            f"차체 {heading:.0f}° / 속도 {self.speed_avg:.1f} (2틱 평균)"
        )
        print(
            f"  제동 예측: 지금 STOP하면 ({start[0]:.1f}, {start[1]:.1f})에서 멈춤 (현재 위치에서 "
            f"{math.dist(pos, start):.1f}) -> 여기서 진지 계산"
        )
        if zone:
            print(
                f"  알려진 위험: {zone.id} 중심 ({zone.x:.0f}, {zone.z:.0f}) 반경 {zone.radius:.0f} -> "
                f"구역 안이라 제외한 진지 {len(self.excluded)}개: "
                f"{', '.join(c.id for c in self.excluded) if self.excluded else '없음'}"
            )
        else:
            print("  위험 위치 정보 없음 -> 구역 제외 없이 가장 빠른 진지")
        if not ch.found:
            print(f"  진지 선택 실패: {ch.message} -> 정지")
            self.mode = "DONE"
            self.pending = ("done", t)
            return
        self.pred_total = ch.eta_sec  # 제동/유지 포함 총 시간
        self.straight = choose_by_straight(pos, usable_checkpoints(self.grid, self.allowed))
        self.sig_ctx = (
            self.grid,
            start,
            heading,
            self.allowed,
            speed_kw,
        )  # [수정 3] 채점은 도착 후에
        how = (
            f"속도 유지 (꺾기 {ch.turn_deg:.0f}° <= {KEEP_DEG:.0f}°, 제동 안 함)"
            if ch.keep_speed
            else f"제동 후 회전 (꺾기 {ch.turn_deg:.0f}°)"
        )
        print(
            f"  ▶ 선택: {ch.checkpoint.id} ({ch.checkpoint.note}) / {how} / 경로 {ch.length:.1f} / "
            f"예상 {self.pred_total:.1f}초 / 판단 {self.decide_ms:.1f} ms"
        )
        print(f"  ▷ 직선 기준이었다면: {self.straight.id if self.straight else '-'}\n")

        if ch.keep_speed:  # [수정 7] 제동 없이 이어서
            self.wps = (
                [pos] + list(ch.waypoints) if math.dist(pos, start) > 1.0 else list(ch.waypoints)
            )
            self.braking = False
        else:
            self.wps = list(ch.waypoints)
            self.braking = self.brake_sec > 0
        self.wp_idx = 1
        self.brake_t0 = t
        self.last_replan_t = t
        self.mode = "TO_CP"

    def end_brake(self, pos, t):
        """제동 끝 -> 실제로 멈춘 자리에서 같은 진지까지 경로만 다시 계획"""
        self.braking = False
        self.stop_actual = pos
        gap = math.dist(pos, self.pred_start) if self.pred_start else 0.0
        ok = self.replan_cp(pos)
        self.brake_wps = list(self.wps) if ok else []
        self.last_replan_t = t
        tail = (
            f"진지 {self.choice.checkpoint.id}까지 다시 계획 {len(self.wps)}점, 길이 {path_length(self.wps):.1f}"
            if ok
            else "재계획 실패 -> 처음 계획 유지"
        )
        print(
            f"[제동 완료] {t:.1f}초 (신호 후 {t - self.signal['t']:.1f}초) / 위치 ({pos[0]:.1f}, {pos[1]:.1f}) / "
            f"예측 지점과 차이 {gap:.1f} / {tail}"
        )

    def evaluate(self):
        """[수정 3] 채점: 신호 때와 같은 조건으로 진지마다 A* -> 도착 시간 순위"""
        if self.evaluated or self.sig_ctx is None or not (self.choice and self.choice.found):
            return
        grid, start, heading, cps, speed_kw = self.sig_ctx
        t0 = time.perf_counter()
        self.ranking = oracle_eta(grid, start, cps, heading, **speed_kw)
        self.verdict = judge_eta(self.choice, self.ranking)
        self.oracle_ms = (time.perf_counter() - t0) * 1000
        self.evaluated = True
        print(f"  [채점] 도착 시간 순위 상위 3 (신호 순간 기준, 계산 {self.oracle_ms:.0f} ms):")
        for i, (cp, eta, turn, length) in enumerate(self.ranking[:3], 1):
            how = "속도 유지" if turn <= KEEP_DEG and speed_kw["v0"] > 1.0 else "제동 후 회전"
            print(
                f"     {i}. {cp.id}: 예상 {eta:.1f}초 ({how}, 꺾기 {turn:.0f}° + 경로 {length:.1f})"
            )
        print(f"  판정: {self.verdict[1]}")

    def exited_zone(self):
        z = self.signal.get("zone") if self.signal else None
        return z is None or self.t_zone_exit is not None

    def success(self):
        return bool(self.verdict[0]) and not self.collisions and self.exited_zone()

    def arrive(self, pos, t):
        """[수정 5] 진지 도착: 이 틱에는 STOP만 바로 응답, 채점·저장은 멈춘 뒤에"""
        cp = self.choice.checkpoint
        self.t_cp_arrive = t
        self.mode = "AT_CP"
        self.pending = ("arrive", t)
        print(
            f"[진지 도착] {cp.id} / {t:.1f}초 (신호 후 {t - self.signal['t']:.1f}초, 예상 {self.pred_total:.1f}초) "
            f"/ 속도 {self.speed:.1f} -> 정지, {SETTLE_SEC}초 뒤 채점·저장"
        )
        return jsonify(cmd("STOP", 1.0))

    def after_arrive_collisions(self):
        if self.t_cp_arrive is None:
            return 0
        return sum(1 for ct in self.collision_t if ct >= self.t_cp_arrive)

    def finish_pending(self, t, force=False):
        """멈춘 뒤 채점·저장 (도착 후 충돌까지 기록에 들어가게)"""
        if self.pending is None:
            return
        kind, t_stop = self.pending
        waited = t - t_stop
        if not force:
            if waited < SETTLE_SEC:
                return
            if self.speed > SETTLE_SPEED and waited < SETTLE_MAX:
                return
        self.pending = None
        if kind == "arrive":
            sig_t = self.signal["t"]
            self.evaluate()
            zone_txt = (
                f"위험 구역 이탈 신호 후 {self.t_zone_exit - sig_t:.1f}초"
                if self.t_zone_exit
                else "위험 구역을 못 빠져나감"
            )
            print(
                f"[결과] 진지 {self.choice.checkpoint.id} / 신호 후 {self.t_cp_arrive - sig_t:.1f}초 "
                f"(예상 {self.pred_total:.1f}초) / {zone_txt} / 정지 회전 {self.pivots_after_signal}회 / "
                f"재계획 {len(self.replans)}회 / 코너·진지 앞 감속 {self.corner_brakes}회 / 충돌 {len(self.collisions)}회 "
                f"(도착 후 {self.after_arrive_collisions()}회) / {'성공 ✅' if self.success() else '실패 ❌'}"
            )
            print(
                "  재출발하려면: Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume"
            )
        self.save(t)

    def track_zone(self, pos, t):
        z = self.signal.get("zone") if self.signal else None
        if z is None or self.t_zone_exit is not None:
            return
        depth = z.radius - math.dist(pos, z.pos)
        if depth > 0:
            self.max_depth = max(self.max_depth, depth)
        else:
            self.t_zone_exit = t
            print(
                f"[위험 구역 이탈] {t:.1f}초 (신호 후 {t - self.signal['t']:.1f}초, 가장 깊이 {self.max_depth:.1f})"
            )

    def escape_brake(self, pos, target, last):
        """[수정 10] 회피 주행 중 코너·진지 앞 감속이 필요한가 (도착 시간 계산과 같은 규칙)"""
        cp = self.choice.checkpoint
        if self.wp_idx >= last:  # 마지막 구간: 진지 앞
            return need_brake_arrive(self.speed, math.dist(pos, cp.pos), cp.radius)
        return need_brake(
            self.speed, math.dist(pos, target), corner_limit(self.turn_at(self.wp_idx))
        )

    def turn_at(self, i):
        if i <= 0 or i >= len(self.wps) - 1:
            return 0.0
        return abs(
            adiff(bearing(self.wps[i], self.wps[i + 1]), bearing(self.wps[i - 1], self.wps[i]))
        )

    # ---------- 저장 ----------
    def save(self, t):
        if self.base is None:
            return
        self.evaluate()
        self.saved = True
        found = bool(self.choice and self.choice.found)
        cp = self.choice.checkpoint.id if found else None
        sig_t = self.signal["t"] if self.signal else None

        def r1(p):
            return [round(p[0], 1), round(p[1], 1)] if p else None

        result = {
            "test": TEST_LABEL,
            "map": self.map.name,
            "success": self.success(),
            "choice_result": self.verdict[1],
            "exited_zone": self.exited_zone(),
            "obstacles": len(SIM_OBSTACLES),
            "walls": len(SIM_WALLS),
            "checkpoints": len(SIM_CPS),
            "excluded_in_zone": [c.id for c in self.excluded],
            "signal": None
            if not self.signal
            else {
                "source": self.signal["source"],
                "time_sec": round(sig_t, 2),
                "pos": r1(self.signal["pos"]),
            },
            "predicted_stop": r1(self.pred_start),
            "actual_stop": r1(self.stop_actual),
            "stop_error": round(math.dist(self.pred_start, self.stop_actual), 2)
            if self.pred_start and self.stop_actual
            else None,
            "chosen": cp,
            "decide_ms": round(self.decide_ms, 1),
            "oracle_ms": round(self.oracle_ms, 1),
            "chosen_turn_deg": round(self.choice.turn_deg, 1) if found else None,
            "keep_speed": bool(self.choice.keep_speed) if found else None,
            "corner_brakes": self.corner_brakes,
            "predicted_total_sec": round(self.pred_total, 2) if self.pred_total else None,
            "cp_arrive_after_signal_sec": round(self.t_cp_arrive - sig_t, 2)
            if self.t_cp_arrive and sig_t
            else None,
            "zone_exit_after_signal_sec": round(self.t_zone_exit - sig_t, 2)
            if self.t_zone_exit and sig_t
            else None,
            "zone_max_depth": round(self.max_depth, 2),
            "pivots_after_signal": self.pivots_after_signal,
            "replans": [{"t": r[0], "mode": r[1], "reason": r[2]} for r in self.replans],
            "straight_choice": self.straight.id if self.straight else None,
            "ranking_top3": [
                {
                    "checkpoint": c.id,
                    "eta_sec": round(e, 2),
                    "turn_deg": round(tn, 1),
                    "length": round(L, 2),
                }
                for c, e, tn, L in self.ranking[:3]
            ],
            "known_zone": None
            if not (self.signal and self.signal.get("zone"))
            else {
                "id": self.signal["zone"].id,
                "pos": r1(self.signal["zone"].pos),
                "radius": self.signal["zone"].radius,
            },
            "collisions": self.collisions,
            "collisions_after_arrive": self.after_arrive_collisions(),
            "total_time_sec": round(t, 2),
        }
        with open(with_ext(self.base, "json"), "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)

        m = self.map
        m.obstacles = list(SIM_OBSTACLES)
        m.checkpoints = usable_checkpoints(self.grid, self.allowed) if self.grid else []
        arrive = f"{self.t_cp_arrive - sig_t:.1f}초" if self.t_cp_arrive and sig_t else "-"
        fig, ax = viz.new_figure(
            f"{TEST_LABEL}: 진지 {cp} 신호 후 {arrive} / 재계획 {len(self.replans)}회 / "
            f"충돌 {len(self.collisions)}회 (도착 후 {self.after_arrive_collisions()})"
        )
        viz.draw_map(ax, m, self.grid)
        for wl in SIM_WALLS:
            ax.plot(
                [wl.x_min, wl.x_max, wl.x_max, wl.x_min, wl.x_min],
                [wl.z_min, wl.z_min, wl.z_max, wl.z_max, wl.z_min],
                color="#111827",
                lw=2.5,
            )
        for z in m.danger_zones:
            ax.add_patch(
                Circle(
                    z.pos,
                    z.radius,
                    facecolor="#ef4444",
                    alpha=0.12,
                    edgecolor="#dc2626",
                    lw=1.0,
                    ls="--",
                )
            )
        kz = self.signal.get("zone") if self.signal else None
        if kz:  # 신호로 전달된 위험 (진지 제외에 실제로 쓴 것)
            ax.add_patch(Circle(kz.pos, kz.radius, facecolor="none", edgecolor="#b91c1c", lw=2.0))
            ax.plot([], [], "o", mfc="none", mec="#b91c1c", mew=2, label="신호로 전달된 위험 위치")
        for c in self.excluded:
            ax.plot(*c.pos, "x", color="#6b7280", markersize=9, mew=2, zorder=6)
        if self.excluded:
            ax.plot([], [], "x", color="#6b7280", mew=2, label="위험 구역 안이라 제외한 진지")
        viz.draw_path(
            ax,
            self.goal_wps,
            color="#93c5fd",
            label="처음 목적지 경로",
            lw=1.5,
            marker=None,
            style="--",
        )
        if found:
            viz.draw_path(
                ax, self.choice.waypoints, color="#f59e0b", label=f"처음 계획: 진지 {cp}", lw=2.0
            )
        if self.brake_wps:
            viz.draw_path(ax, self.brake_wps, color="#16a34a", label="제동 후 다시 계획", lw=2.0)
        viz.draw_path(ax, self.trail, color="#dc2626", label="실제 주행", lw=1.5, marker=None)
        if self.signal:
            ax.plot(
                *self.signal["pos"],
                "X",
                color="#dc2626",
                markersize=12,
                label=f"위험 신호 ({self.signal['source']})",
                zorder=6,
            )
        if self.pred_start and self.signal and self.pred_start != self.signal["pos"]:
            ax.plot(
                *self.pred_start,
                "^",
                color="#0891b2",
                markersize=9,
                label="제동 예측 지점",
                zorder=7,
            )
        if self.stop_actual:
            ax.plot(
                *self.stop_actual,
                "s",
                color="#0891b2",
                markersize=7,
                label="실제 멈춘 지점",
                zorder=7,
            )
        for rt, _, _ in self.replans:
            if self.trail_t:
                k = min(range(len(self.trail_t)), key=lambda i: abs(self.trail_t[i] - rt))
                ax.plot(*self.trail[k], "o", color="#7c3aed", markersize=7, zorder=6)
        if self.replans:
            ax.plot([], [], "o", color="#7c3aed", label="경로 이탈 → 재계획")
        ax.legend(loc="lower left", fontsize=7)
        out = viz.save(fig, with_ext(self.base, "png"))
        print(f"[저장] logs/M2/{out.name} (+ csv, json)")


S = State()


# ---------------- 시뮬레이터 엔드포인트 ----------------
@app.route("/init", methods=["GET"])
def init():
    global S
    S = State()
    sx, sz = S.map.start
    print(
        f"[init] {TEST_LABEL} / 출발 ({sx}, {sz}) / 목적지 {S.map.goal} / "
        f"장애물 {len(SIM_OBSTACLES)}개 (벽 {len(SIM_WALLS)}개 -> 진지 후보 {len(SIM_CPS)}개)"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": sx,
            "blStartY": START_Y,
            "blStartZ": sz,
            "rdStartX": RED_START[0],
            "rdStartY": RED_START[1],
            "rdStartZ": RED_START[2],
            "trackingMode": True,
            "detectMode": False,
            "logMode": False,
            "stereoCameraMode": False,
            "enemyTracking": False,
            "saveSnapshot": False,
            "saveLog": False,
            "saveLidarData": False,
            "lux": 30000,
            "destoryObstaclesOnHit": False,
        }
    )


@app.route("/danger", methods=["POST"])
def danger():
    """수동 위험 신호. 본문에 {"x":..,"z":..,"r":..}를 보내면 위험 위치도 같이 전달"""
    if S.mode != "GOAL":
        return jsonify({"status": "ignored", "mode": S.mode})
    data = request.get_json(silent=True) or {}
    S.manual_zone = None
    if all(k in data for k in ("x", "z", "r")):
        S.manual_zone = SignalZone("MANUAL", float(data["x"]), float(data["z"]), float(data["r"]))
    S.manual_signal = True
    where = (
        f"위치 ({S.manual_zone.x:.0f}, {S.manual_zone.z:.0f}) 반경 {S.manual_zone.radius:.0f}"
        if S.manual_zone
        else "위치 정보 없음"
    )
    print(f"[수동 신호] '위험' 접수 / {where}")
    return jsonify({"status": "OK"})


@app.route("/resume", methods=["POST"])
def resume():
    if S.mode != "AT_CP":
        return jsonify({"status": "ignored", "mode": S.mode})
    S.manual_resume = True
    print("[수동 신호] '재출발' 접수")
    return jsonify({"status": "OK"})


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/info", methods=["POST"])
def info():
    return jsonify({"status": "success", "control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    global SIM_OBSTACLES, SIM_WALLS, SIM_CPS
    data = request.get_json(silent=True) or {}
    obs = data.get("obstacles", data if isinstance(data, list) else [])
    SIM_OBSTACLES = [
        Obstacle(
            f"sim_{i:02d}",
            float(o["x_min"]),
            float(o["x_max"]),
            float(o["z_min"]),
            float(o["z_max"]),
        )
        for i, o in enumerate(obs)
    ]
    SIM_WALLS, others = split_walls(SIM_OBSTACLES)
    SIM_CPS = checkpoints_from_walls(SIM_WALLS, S.map.map_size)
    if S.mode == "GOAL":
        S.need_plan = True
    print(
        f"[장애물] {len(SIM_OBSTACLES)}개 수신 -> 벽 {len(SIM_WALLS)}개 (진지 후보 {len(SIM_CPS)}개) / "
        f"일반 장애물 {len(others)}개"
    )
    return jsonify({"status": "success", "message": "Obstacle data received"})


@app.route("/set_destination", methods=["POST"])
def set_destination():
    return jsonify({"status": "OK", "message": "M2 시험에서는 지도 목적지를 사용"})


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    return jsonify({"status": "OK", "message": "Bullet impact data received"})


@app.route("/collision", methods=["POST"])
def collision():
    data = request.get_json(silent=True) or {}
    t = time.time() - S.t0
    S.collisions.append(data.get("objectName"))
    S.collision_t.append(t)
    note = " (저장 후라 기록에는 안 들어감)" if S.saved else ""
    print(
        f"[충돌 ❌ {len(S.collisions)}회] {t:.1f}초 / {data.get('objectName')} at {data.get('position')}{note}"
    )
    return jsonify({"status": "success", "message": "Collision data received"})


@app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"result": "success"})


@app.route("/get_action", methods=["POST"])
def get_action():
    data = request.get_json(silent=True) or {}
    p = data.get("position", {})
    pos = (float(p.get("x", 0)), float(p.get("z", 0)))
    turret_x = float(data.get("turret", {}).get("x", 0))
    t = time.time() - S.t0
    S.trail.append(pos)
    S.trail_t.append(t)
    if S.base is None:
        S.open_log()

    # 1) 차체 방향 + 실제 속도 추정
    S.hist = (S.hist + [(t, pos)])[-3:]
    if S.prev_pos is not None:
        dt = t - S.prev_t
        if dt > 0.05:
            S.speed = min(SPEED_CAP, math.dist(pos, S.prev_pos) / dt)  # [수정 13] 튀는 값 자르기
        if len(S.hist) == 3 and S.hist[2][0] - S.hist[0][0] > 0.1:  # [수정 13] 2틱 평균
            (t_a, p_a), (_, p_b), (t_c, p_c) = S.hist
            S.speed_avg = min(SPEED_CAP, (math.dist(p_a, p_b) + math.dist(p_b, p_c)) / (t_c - t_a))
        else:
            S.speed_avg = S.speed
        if not S.prev_turning and math.dist(pos, S.prev_pos) > 0.8:
            motion = bearing(S.prev_pos, pos)
            S.offset += 0.3 * adiff(motion, turret_x + S.offset)
    S.prev_pos, S.prev_t = pos, t
    heading = (turret_x + S.offset) % 360

    if S.signal:
        S.track_zone(pos, t)

    # 2) 모드별 처리
    if S.mode == "DONE":
        S.finish_pending(t)  # [수정 5] 멈춘 뒤 저장
        return jsonify(cmd("STOP", 1.0))

    if S.mode == "AT_CP":
        S.finish_pending(t, force=S.manual_resume)
        if S.manual_resume:
            S.manual_resume = False
            S.mode = "GOAL"
            S.need_plan = True
            print(f"[재출발] {t:.1f}초 / 진지 -> 목적지")
        else:
            return jsonify(cmd("STOP", 1.0))

    if S.mode == "GOAL":
        zone_hit = None
        if USE_ZONE_SIGNAL and S.signal is None:
            # 시험용 '적 발견' 장치: 구역에 들어간 순간 그 구역 1개의 정보만 신호와 함께 전달
            z = next((z for z in S.map.danger_zones if z.contains(pos)), None)
            if z:
                zone_hit = SignalZone(z.id, z.pos[0], z.pos[1], z.radius)
        if S.manual_signal or zone_hit:
            src = "수동" if S.manual_signal else f"위험구역 {zone_hit.id}"
            known = S.manual_zone if S.manual_signal else zone_hit
            S.manual_signal = False
            S.go_checkpoint(pos, t, heading, src, known)
            if S.mode == "DONE":
                return jsonify(cmd("STOP", 1.0))
        elif S.need_plan:
            S.plan_goal(pos)
            S.last_replan_t = t

    if not S.wps:
        return jsonify(cmd("STOP", 1.0))

    # 3) 진지 도착 판정
    if S.mode == "TO_CP":
        cp = S.choice.checkpoint
        if math.dist(pos, cp.pos) <= cp.radius:
            return S.arrive(pos, t)

    # 4) [수정 2] 제동 단계: STOP + 진지 쪽 첫 경로점으로 회전, 멈추면 그 자리에서 경로 재계획
    if S.mode == "TO_CP" and S.braking:
        if S.speed <= BRAKE_END_SPEED or t - S.brake_t0 >= BRAKE_MAX_SEC:
            S.end_brake(pos, t)
        else:
            target = S.wps[min(S.wp_idx, len(S.wps) - 1)]
            err = adiff(bearing(pos, target), heading)
            out = turn_cmd(err)
            S.prev_turning = True
            S.write_row(t, "BRAKE", pos, heading, target, err, 0.0, out)
            return jsonify(out)

    # 5) 경로점 진행
    while S.wp_idx < len(S.wps) - 1 and (
        math.dist(pos, S.wps[S.wp_idx]) < WP_REACH
        or passed(pos, S.wps[S.wp_idx - 1], S.wps[S.wp_idx])
    ):
        S.wp_idx += 1
    last = len(S.wps) - 1

    # 6) 목적지 도착 판정
    if (
        S.mode == "GOAL"
        and S.wp_idx == last
        and (math.dist(pos, S.wps[last]) < GOAL_REACH or passed(pos, S.wps[last - 1], S.wps[last]))
    ):
        S.mode = "DONE"
        S.pending = ("done", t)  # [수정 5] 저장은 멈춘 뒤에
        print(
            f"[목적지 도착] {t:.1f}초 / 재계획 {len(S.replans)}회 / 충돌 {len(S.collisions)}회 -> 정지 후 저장"
        )
        return jsonify(cmd("STOP", 1.0))

    # 7) 경로 이탈 감지
    off = S.check_off_path(pos, t)
    if not S.wps:
        return jsonify(cmd("STOP", 1.0))
    last = len(S.wps) - 1

    # 8) 따라가기 명령
    escaping = S.mode == "TO_CP"
    pivot_deg = ESC_PIVOT_DEG if escaping else PIVOT_DEG
    steer_max = ESC_STEER_MAX if escaping else STEER_MAX
    target = S.wps[S.wp_idx]
    err = adiff(bearing(pos, target), heading)
    dist = math.dist(pos, target)

    if abs(err) > pivot_deg:
        out = turn_cmd(err)
        S.prev_turning = True
        if escaping:
            S.pivots_after_signal += 1
    elif escaping and S.escape_brake(pos, target, last):
        out = turn_cmd(err)  # [수정 10] 코너·진지 앞: STOP으로 감속하면서 방향 맞춤
        S.prev_turning = True
        S.corner_brakes += 1
    else:
        if escaping:
            ws_w = esc_speed(abs(err))  # 진지 앞 감속은 위 escape_brake가 담당
        else:
            sharp = S.turn_at(S.wp_idx) >= SHARP_TURN
            slow = (sharp and dist < SLOW_DIST) or (S.wp_idx == last and dist < SLOW_DIST)
            ws_w = SLOW_W if slow else 1.0
        if abs(err) < 3.0:
            out = cmd("W", ws_w)
            S.prev_turning = False
        else:
            out = cmd(
                "W", ws_w, "D" if err * TURN_SIGN > 0 else "A", min(steer_max, abs(err) / 30.0)
            )
            S.prev_turning = True

    S.write_row(t, S.mode, pos, heading, target, err, off, out)
    return jsonify(out)


if __name__ == "__main__":
    print(f"[M2 무작위 시험] {TEST_LABEL} / 지도 {S.map.name} / 포트 {PORT}")
    print("  Wall 2x5 -> 진지 / 나머지 -> 장애물 / 위험 구역 중앙 (150, 150) 반경 20")
    print(f"  진지 후보: 위험 구역 밖(반경 + 진지 반경 + 여유 {ZONE_MARGIN})만")
    print(
        f"  진지 선택: 도착 시간 (꺾기 ÷ {TURN_RATE:.0f}°/초 + 가속 {ACCEL}로 이동, 최고 {TANK_SPEED} "
        f"+ {ESC_PIVOT_DEG:.0f}° 넘는 꺾임은 정지 회전 + 굽은 길 감속)"
    )
    print(
        f"  출발 방식: 꺾기 {KEEP_DEG:.0f}° 이하면 속도 유지, 아니면 즉시 제동(감속 {BRAKE_DECEL}) 후 회전"
    )
    print(
        f"  코너 감속: 꺾임 {CURVE_FREE_DEG:.0f}~{ESC_PIVOT_DEG:.0f}°는 속도 {CORNER_SPEED:.0f} 이하, "
        f"{ESC_PIVOT_DEG:.0f}° 초과는 정지로 진입 / 진지 앞: 중심을 {ARRIVE_OVERSHOOT:.0f} 넘게 지나칠 것 같으면 STOP "
        f"(틱 {TICK_SEC}초 기준)"
    )
    print(
        "  위험 정보: 신호 전 0 / 신호와 함께 그 위험 위치만 (자동=들어간 구역, 수동=좌표 보냈을 때만)"
    )
    print("  수동 '위험':  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger")
    print(
        "  수동 '위험' + 위치:  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger "
        '-ContentType "application/json" -Body \'{"x":150,"z":150,"r":20}\''
    )
    print("  재출발:      Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume")
    print("  시뮬레이터: Request Port 5000 -> Run -> Restart")
    app.run(host="0.0.0.0", port=PORT, threaded=False)
