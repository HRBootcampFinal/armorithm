# ============================================================
# 셀19-1: experiments/planning/m2/sim_stage2.py  (회피 모드 개선판)
#  - M2 시뮬레이터 검증: 목적지로 가다가 '위험' 신호 -> 가장 가까운 진지로 방향 전환
#  - 위험 신호 두 가지
#      B. 위험 구역: 지도 json의 danger_zones 동그라미에 들어가면 자동
#      C. 수동:     터미널에서  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger
#  - 진지 도착 후 재출발(선택):  Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume
#  - 개선: 진지로 피할 때(TO_CP)는 멈추지 않고 달리면서 꺾음 (70° 넘을 때만 정지 회전),
#          진지 8 앞까지 감속 안 함, 신호 후 위험 구역 체류 시간 측정
#  - 저장: logs/M2/날짜_2_회피모드개선테스트_번호.csv / .png / .json
#  - 실행: python -m experiments.planning.m2.sim_stage2
# ============================================================
import csv
import json
import math
import time
import logging

import matplotlib

matplotlib.use("Agg")  # 서버 안에서 그림 저장만 (창 띄우지 않음)
from matplotlib.patches import Circle

from flask import Flask, request, jsonify

from tank_autonomy.decide.planning.common.config import MAPS_DIR
from tank_autonomy.decide.planning.common.map_loader import load_map, Obstacle
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.smoothing import smooth_path, path_length
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common import viz
from tank_autonomy.decide.planning.m2.checkpoint import (
    choose_nearest,
    choose_by_straight,
    oracle,
    judge,
)

# ---------------- 시험 설정 ----------------
STAGE = 2
TEST_LABEL = "회피모드개선테스트"  # 파일 이름에 들어갈 시험 이름
MAP_FILE = MAPS_DIR / "test_map_05_checkpoint.json"
USE_VIRTUAL = True  # True: 지도 json의 벽·울타리를 가상 장애물로 피함
USE_ZONE_SIGNAL = True  # True: 위험 구역에 들어가면 자동 신호 (False면 수동 신호만)
PORT = 5000
START_Y = 10.0  # /init 시작 높이 (샘플 코드 기본값)
RED_START = (10.0, 10.0, 290.0)  # 적 전차는 방해 안 되게 북서쪽 구석

# 평소 주행 (목적지로 갈 때)
WP_REACH = 6.0  # 경로점 도착 판정 거리
GOAL_REACH = 4.0  # 목적지 도착 판정 거리
PIVOT_DEG = 25.0  # 방향 차이가 이보다 크면 멈춰서 제자리 회전
STEER_MAX = 0.6  # 달리면서 꺾는 세기 최대
SLOW_DIST = 15.0  # 크게 꺾는 점/마지막 점까지 이보다 가까우면 감속
SHARP_TURN = 30.0  # 이 각도 이상 꺾이면 '크게 꺾는 점'
SLOW_W = 0.4  # 감속 시 전진 weight

# 회피 주행 (진지로 피할 때)
ESC_PIVOT_DEG = 70.0  # 이보다 클 때만 멈춰서 회전 (그 아래는 달리면서 꺾음)
ESC_STEER_MAX = 1.0  # 달리면서 꺾는 세기 최대 (최대로 빨리 꺾기)
ESC_SLOW_DIST = 8.0  # 진지까지 이보다 가까워야 감속 (진지 반경 5 안에만 들어가면 되므로)

TICK_SEC = 0.55  # /get_action 대략 주기
PIVOT_RATE = 40.0  # 제자리 회전 속도 (°/초)
TURN_SIGN = 1  # D = 시계방향(각도 증가)
FREE_SEARCH = 20.0  # 출발 칸이 막혔을 때 빈 칸을 찾는 최대 거리

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)

SIM_OBSTACLES = []  # 시뮬레이터 장애물 (Restart해도 유지)


# ---------------- 유틸 ----------------
def bearing(a, b):
    """a -> b 방향 (0° = +z, 시계방향)"""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def adiff(target, cur):
    """target - cur 를 -180~180 으로"""
    return (target - cur + 180) % 360 - 180


def passed(pos, prev_wp, wp):
    """구간(prev_wp -> wp) 방향으로 봤을 때 현재 위치가 wp보다 앞이면 True (지나침)"""
    seg = (wp[0] - prev_wp[0], wp[1] - prev_wp[1])
    rel = (pos[0] - wp[0], pos[1] - wp[1])
    return seg[0] * rel[0] + seg[1] * rel[1] > 0


def nearest_free(grid, pos, max_r=FREE_SEARCH):
    """pos가 막힌 칸이면 가장 가까운 빈 칸의 중심 좌표를, 아니면 pos 그대로"""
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


def cmd(ws="", ws_w=0.0, ad="", ad_w=0.0):
    """시뮬레이터 명령 형식"""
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
        self.grid = None
        self.mode = (
            "GOAL"  # GOAL(목적지로) -> TO_CP(진지로) -> AT_CP(진지 도착) -> GOAL(재출발) -> DONE
        )
        self.wps = []
        self.wp_idx = 1
        self.need_plan = True
        self.goal_wps = []  # 처음 계획한 목적지 경로 (그림용)
        self.offset = 0.0  # 차체 방향 = 포탑 각도 + offset
        self.prev_pos = None
        self.prev_turning = True
        self.trail = []
        self.collisions = []
        self.manual_signal = False  # 수동 '위험' 신호 대기
        self.manual_resume = False  # 수동 '재출발' 신호 대기
        self.signal = None  # {"t", "pos", "source", "zone"}
        self.choice = None  # CheckpointChoice
        self.straight = None  # 직선 기준 진지
        self.straight_wps = []
        self.verdict = (None, "")  # (성공 여부, 설명)
        self.decide_ms = 0.0
        self.t_cp_arrive = None
        self.t_zone_exit = None  # 신호 후 위험 구역을 빠져나간 시각
        self.max_depth = 0.0  # 신호 후 위험 구역 안으로 가장 깊이 들어간 정도 (가장자리 기준)
        self.pivots_after_signal = 0  # 신호 후 멈춰서 회전한 횟수
        self.t0 = time.time()
        self.base = None  # 로그 파일 기본 이름

    # ---- 기록 ----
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
                    "경로점번호",
                    "목표x",
                    "목표z",
                    "방향오차",
                    "전후",
                    "전후세기",
                    "좌우",
                    "좌우세기",
                ]
            )
        print(f"[기록] {with_ext(self.base, 'csv').name}")

    def obstacles(self):
        return (self.map.obstacles if USE_VIRTUAL else []) + SIM_OBSTACLES

    def build(self):
        m = self.map
        saved = m.obstacles
        m.obstacles = self.obstacles()
        self.grid = build_grid(m)
        m.obstacles = saved

    # ---- 계획 ----
    def plan_goal(self, pos):
        """현재 위치 -> 목적지"""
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
            f"[계획] 목적지 경로 / 경로점 {len(self.wps)}개 / 길이 {path_length(self.wps):.1f} / {r.elapsed_ms:.0f} ms"
        )

    def go_checkpoint(self, pos, t, source, zone=None):
        """'위험' 신호 -> 가장 가까운 진지 선택 + 경로 전환"""
        self.build()
        start = nearest_free(self.grid, pos) or pos
        t0 = time.perf_counter()
        ch = choose_nearest(self.grid, start, self.map.checkpoints)
        self.decide_ms = (time.perf_counter() - t0) * 1000
        self.signal = {"t": t, "pos": pos, "source": source, "zone": zone}
        print(f"\n[⚠ 위험 신호 - {source}] {t:.1f}초 / 위치 ({pos[0]:.1f}, {pos[1]:.1f})")
        if not ch.found:
            print(f"  진지 선택 실패: {ch.message} -> 정지")
            self.choice = ch
            self.mode = "DONE"
            return
        self.choice = ch
        # 비교·채점 (주행에는 안 씀)
        self.straight = choose_by_straight(start, self.map.checkpoints)
        r_st = astar(self.grid, start, self.straight.pos, goal_radius=self.straight.radius)
        self.straight_wps = smooth_path(self.grid, r_st.cells, start) if r_st.found else []
        self.verdict = judge(ch, oracle(self.grid, start, self.map.checkpoints))
        print(f"  ▶ 선택: {ch.checkpoint.id} / 경로 {ch.length:.1f} / 판단 {self.decide_ms:.1f} ms")
        print(
            f"  ▷ 직선 기준이었다면: {self.straight.id} (실제 경로 {path_length(self.straight_wps):.1f})"
        )
        print(f"  판정: {self.verdict[1]}\n")
        self.wps = ch.waypoints if start == pos else [pos] + ch.waypoints
        self.wp_idx = 1
        self.mode = "TO_CP"

    def track_zone(self, pos, t):
        """신호 후 위험 구역 체류 시간 / 깊이 기록"""
        z = self.signal.get("zone") if self.signal else None
        if z is None or self.t_zone_exit is not None:
            return
        depth = z.radius - math.dist(pos, z.pos)  # 양수면 구역 안 (가장자리에서 들어간 거리)
        if depth > 0:
            self.max_depth = max(self.max_depth, depth)
        else:
            self.t_zone_exit = t
            print(
                f"[위험 구역 이탈] {t:.1f}초 (신호 후 {t - self.signal['t']:.1f}초, "
                f"가장 깊이 {self.max_depth:.1f} 들어감)"
            )

    def turn_at(self, i):
        if i <= 0 or i >= len(self.wps) - 1:
            return 0.0
        return abs(
            adiff(bearing(self.wps[i], self.wps[i + 1]), bearing(self.wps[i - 1], self.wps[i]))
        )

    # ---- 결과 저장 ----
    def save(self, t):
        if self.base is None:
            return
        cp = self.choice.checkpoint.id if self.choice and self.choice.found else None
        sig_t = self.signal["t"] if self.signal else None
        result = {
            "map": self.map.name,
            "success": self.verdict[0],
            "result": self.verdict[1],
            "signal": None
            if not self.signal
            else {
                "source": self.signal["source"],
                "time_sec": round(sig_t, 2),
                "pos": [round(self.signal["pos"][0], 1), round(self.signal["pos"][1], 1)],
            },
            "chosen": cp,
            "decide_ms": round(self.decide_ms, 1),
            "cp_path_length": round(self.choice.length, 2)
            if self.choice and self.choice.found
            else None,
            "cp_arrive_after_signal_sec": round(self.t_cp_arrive - sig_t, 2)
            if self.t_cp_arrive and sig_t
            else None,
            "zone_exit_after_signal_sec": round(self.t_zone_exit - sig_t, 2)
            if self.t_zone_exit and sig_t
            else None,
            "zone_max_depth": round(self.max_depth, 2),
            "pivots_after_signal": self.pivots_after_signal,
            "straight_choice": self.straight.id if self.straight else None,
            "straight_real_length": round(path_length(self.straight_wps), 2)
            if self.straight_wps
            else None,
            "collisions": self.collisions,
            "total_time_sec": round(t, 2),
        }
        with open(with_ext(self.base, "json"), "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)

        m = self.map
        saved = m.obstacles
        m.obstacles = self.obstacles()
        arrive = f"{self.t_cp_arrive - sig_t:.1f}초" if self.t_cp_arrive and sig_t else "-"
        fig, ax = viz.new_figure(
            f"M2 회피 모드: {cp} 도착 신호 후 {arrive} / 판단 {self.decide_ms:.0f} ms / "
            f"충돌 {len(self.collisions)}회"
        )
        viz.draw_map(ax, m, self.grid)
        for z in m.danger_zones:
            ax.add_patch(
                Circle(
                    z.pos, z.radius, facecolor="#ef4444", alpha=0.18, edgecolor="#dc2626", lw=1.5
                )
            )
            ax.text(
                z.x,
                z.z - z.radius - 6,
                z.id,
                ha="center",
                fontsize=8,
                color="#b91c1c",
                fontweight="bold",
            )
        viz.draw_path(
            ax,
            self.goal_wps,
            color="#93c5fd",
            label="원래 목적지 경로",
            lw=1.5,
            marker=None,
            style="--",
        )
        if self.straight_wps:
            viz.draw_path(
                ax,
                self.straight_wps,
                color="#9ca3af",
                label=f"직선 기준 {self.straight.id} 실제 경로",
                lw=2,
                marker=None,
                style="--",
            )
        if self.choice and self.choice.found:
            viz.draw_path(
                ax, self.choice.waypoints, color="#f59e0b", label=f"계획: 진지 {cp}", lw=2.5
            )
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
        ax.legend(loc="lower right", fontsize=7)
        m.obstacles = saved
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
        f"[init] {S.map.name} / 출발 ({sx}, {sz}) / 목적지 {S.map.goal} / 진지 {len(S.map.checkpoints)}개 / "
        f"위험 구역 {len(S.map.danger_zones)}개 / 시뮬레이터 장애물 {len(SIM_OBSTACLES)}개"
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
    """C. 수동 '위험' 신호 (다음 틱에 진지 찾기)"""
    if S.mode != "GOAL":
        return jsonify({"status": "ignored", "mode": S.mode})
    S.manual_signal = True
    print("[수동 신호] '위험' 접수 -> 다음 틱에 진지 찾기")
    return jsonify({"status": "OK"})


@app.route("/resume", methods=["POST"])
def resume():
    """진지 도착 후 '재출발' 신호 -> 다시 목적지로"""
    if S.mode != "AT_CP":
        return jsonify({"status": "ignored", "mode": S.mode})
    S.manual_resume = True
    print("[수동 신호] '재출발' 접수 -> 다음 틱에 목적지로")
    return jsonify({"status": "OK"})


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/info", methods=["POST"])
def info():
    return jsonify({"status": "success", "control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    global SIM_OBSTACLES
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
    if S.mode == "GOAL":
        S.need_plan = True
    print(f"[장애물] 시뮬레이터 장애물 {len(SIM_OBSTACLES)}개 수신")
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
    S.collisions.append(data.get("objectName"))
    print(f"[충돌 ❌ {len(S.collisions)}회] {data.get('objectName')} at {data.get('position')}")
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
    if S.base is None:
        S.open_log()

    # 1) 차체 방향 추정
    if S.prev_pos is not None and not S.prev_turning and math.dist(pos, S.prev_pos) > 0.8:
        motion = bearing(S.prev_pos, pos)
        S.offset += 0.3 * adiff(motion, turret_x + S.offset)
    S.prev_pos = pos
    heading = (turret_x + S.offset) % 360

    # 신호 후 위험 구역 체류 기록
    if S.signal:
        S.track_zone(pos, t)

    # 2) 모드별 처리
    if S.mode == "DONE":
        return jsonify(cmd("STOP", 1.0))

    if S.mode == "AT_CP":
        if S.manual_resume:  # 재출발 신호가 오면 다시 목적지로
            S.manual_resume = False
            S.mode = "GOAL"
            S.need_plan = True
            print(f"[재출발] {t:.1f}초 / 진지 -> 목적지")
        else:
            return jsonify(cmd("STOP", 1.0))  # 진지에서 대기

    if S.mode == "GOAL":
        zone_hit = None
        if USE_ZONE_SIGNAL and S.signal is None:
            zone_hit = next((z for z in S.map.danger_zones if z.contains(pos)), None)
        if S.manual_signal or zone_hit:
            src = "수동" if S.manual_signal else f"위험구역 {zone_hit.id}"
            S.manual_signal = False
            S.go_checkpoint(pos, t, src, zone_hit)
            if S.mode == "DONE":
                S.save(t)
                return jsonify(cmd("STOP", 1.0))
        elif S.need_plan:
            S.plan_goal(pos)

    if not S.wps:
        return jsonify(cmd("STOP", 1.0))

    # 3) 경로점 진행
    while S.wp_idx < len(S.wps) - 1 and (
        math.dist(pos, S.wps[S.wp_idx]) < WP_REACH
        or passed(pos, S.wps[S.wp_idx - 1], S.wps[S.wp_idx])
    ):
        S.wp_idx += 1
    last = len(S.wps) - 1

    # 4) 도착 판정
    if S.mode == "TO_CP":
        cp = S.choice.checkpoint
        if math.dist(pos, cp.pos) <= cp.radius:
            S.t_cp_arrive = t
            S.mode = "AT_CP"
            ok = "성공 ✅" if S.verdict[0] and not S.collisions else "실패 ❌"
            zone_txt = (
                f"위험 구역 이탈 신호 후 {S.t_zone_exit - S.signal['t']:.1f}초"
                if S.t_zone_exit
                else "위험 구역 정보 없음(수동 신호)"
            )
            print(
                f"[진지 도착] {cp.id} / {t:.1f}초 (신호 후 {t - S.signal['t']:.1f}초) / {zone_txt} / "
                f"정지 회전 {S.pivots_after_signal}회 / 충돌 {len(S.collisions)}회 / {ok}"
            )
            print(
                "  재출발하려면: Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume"
            )
            S.save(t)
            return jsonify(cmd("STOP", 1.0))
    elif S.wp_idx == last and (
        math.dist(pos, S.wps[last]) < GOAL_REACH or passed(pos, S.wps[last - 1], S.wps[last])
    ):
        S.mode = "DONE"
        print(f"[목적지 도착] {t:.1f}초 / 충돌 {len(S.collisions)}회")
        S.save(t)
        return jsonify(cmd("STOP", 1.0))

    # 5) 따라가기 명령 (회피 중이면 회피 주행 설정 사용)
    escaping = S.mode == "TO_CP"
    pivot_deg = ESC_PIVOT_DEG if escaping else PIVOT_DEG
    steer_max = ESC_STEER_MAX if escaping else STEER_MAX

    target = S.wps[S.wp_idx]
    err = adiff(bearing(pos, target), heading)
    dist = math.dist(pos, target)

    if abs(err) > pivot_deg:
        # 너무 많이 틀어짐 -> 멈춰서 제자리 회전
        w = min(1.0, max(0.15, abs(err) / (PIVOT_RATE * TICK_SEC)))
        out = cmd("STOP", 1.0, "D" if err * TURN_SIGN > 0 else "A", w)
        S.prev_turning = True
        if escaping:
            S.pivots_after_signal += 1
    else:
        # 달리면서 꺾기
        if escaping:
            slow = S.wp_idx == last and math.dist(pos, S.choice.checkpoint.pos) < ESC_SLOW_DIST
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

    with open(with_ext(S.base, "csv"), "a", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerow(
            [
                round(t, 2),
                S.mode,
                round(pos[0], 2),
                round(pos[1], 2),
                round(heading, 1),
                S.wp_idx,
                round(target[0], 1),
                round(target[1], 1),
                round(err, 1),
                out["moveWS"]["command"],
                out["moveWS"]["weight"],
                out["moveAD"]["command"],
                out["moveAD"]["weight"],
            ]
        )
    print(
        f"[{t:6.1f}s] {S.mode:5s} 위치 ({pos[0]:6.1f},{pos[1]:6.1f}) 방향 {heading:5.1f}° -> WP{S.wp_idx} "
        f"오차 {err:+6.1f}° | {out['moveWS']['command']}{out['moveWS']['weight']:.1f} {out['moveAD']['command']}"
    )
    return jsonify(out)


if __name__ == "__main__":
    print(f"[M2 시뮬레이터 시험] {TEST_LABEL} / 지도 {S.map.name} / 포트 {PORT}")
    print(
        f"  위험 구역 자동 신호: {'켬' if USE_ZONE_SIGNAL else '끔'} / 가상 장애물: {'사용' if USE_VIRTUAL else '안 씀'}"
    )
    print(
        f"  회피 주행: {ESC_PIVOT_DEG:.0f}° 넘을 때만 정지 회전 / 꺾는 세기 최대 {ESC_STEER_MAX} / "
        f"진지 {ESC_SLOW_DIST:.0f} 앞부터 감속"
    )
    print("  수동 '위험':  Invoke-RestMethod -Method Post -Uri http://localhost:5000/danger")
    print("  재출발:      Invoke-RestMethod -Method Post -Uri http://localhost:5000/resume")
    print("  시뮬레이터: Request Port 5000 -> Run -> Restart")
    app.run(host="0.0.0.0", port=PORT, threaded=False)
