# ============================================================
# 셀12-3: experiments/planning/m1/sim_stage1.py  (파일 이름 규칙 적용판)
#  - USE_VIRTUAL=False: 시뮬레이터에 실제로 놓은 집만 피함 (json 가상 집 끔)
#  - Restart(/init)해도 받아둔 장애물은 유지
#  - 집을 놓을 때마다(/update_obstacle) 현재 위치에서 다시 계획
#  - 충돌(/collision) 횟수 집계 -> 도착 시 '충돌 0회'면 성공
#  - 저장 이름: 날짜_단계_시험이름_번호.csv / .png  (TEST_LABEL만 바꾸면 됨)
#  - 실행: python -m experiments.planning.m1.sim_stage1
# ============================================================
import csv
import logging
import math
import time

import matplotlib

matplotlib.use("Agg")  # 서버 안에서 그림 저장만 (창 띄우지 않음)

from flask import Flask, jsonify, request

from tank_autonomy.decide.planning.common import viz
from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common.map_loader import Obstacle, load_map
from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path

# ---------------- 시험 설정 ----------------
STAGE = 1  # 파일 이름에 들어갈 단계 번호
TEST_LABEL = "장애물임의설치테스트"  # 파일 이름에 들어갈 시험 이름 (시험 바뀌면 여기만 수정)
PORT = 5000
USE_VIRTUAL = False  # True: json 지도의 가상 집도 같이 피함 / False: 시뮬레이터 집만
START_Y = 10.0  # /init 시작 높이 (샘플 코드 기본값)
RED_START = (10.0, 10.0, 290.0)  # 적 전차는 경로와 먼 북서쪽 구석에 둠
WP_REACH = 6.0  # 경로점 도착 판정 거리
GOAL_REACH = 4.0  # 최종 도착 판정 거리
PIVOT_DEG = 25.0  # 방향 차이가 이보다 크면 멈춰서 제자리 회전
TICK_SEC = 0.55  # /get_action 대략 주기 (회전량 계산용)
PIVOT_RATE = 40.0  # 제자리 회전 속도 (°/초, weight 1.0 기준)
TURN_SIGN = 1  # D = 시계방향(각도 증가) 확인됨
SLOW_DIST = 15.0  # 크게 꺾는 경로점까지 이보다 가까우면 감속
SHARP_TURN = 30.0  # 다음 구간과 이 각도 이상 꺾이면 '크게 꺾는 점'
SLOW_W = 0.4  # 감속 시 전진 weight
FREE_SEARCH = 20.0  # 출발 칸이 막혔을 때 빈 칸을 찾는 최대 거리

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)  # 요청마다 찍히는 로그 끄기

SIM_OBSTACLES = []  # 시뮬레이터 장애물 (Restart해도 유지하려고 State 밖에 보관)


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
        self.map = load_map()
        self.grid = None
        self.goal = self.map.goal
        self.wps = []
        self.wp_idx = 1
        self.need_plan = True
        self.done = False
        self.offset = 0.0  # 차체 방향 = 포탑 각도 + offset (포탑은 안 돌림)
        self.prev_pos = None
        self.prev_turning = True
        self.trail = []  # 실제 주행 궤적
        self.uturns = 0
        self.collisions = []  # 충돌한 물체 이름
        self.replans = 0
        self.t0 = time.time()
        self.csv_path = None  # 첫 주행 명령 때 이름을 정함 (Restart마다 새 번호)
        self.png_path = None

    def open_log(self):
        """이번 주행의 csv/png 이름 정하고 csv 헤더 쓰기"""
        base = log_base(STAGE, TEST_LABEL)
        self.csv_path = with_ext(base, "csv")
        self.png_path = with_ext(base, "png")
        with open(self.csv_path, "w", newline="", encoding="utf-8-sig") as f:  # 엑셀 한글 깨짐 방지
            csv.writer(f).writerow(
                [
                    "시간(초)",
                    "x",
                    "z",
                    "포탑각",
                    "차체방향",
                    "보정값",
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
        print(f"[기록] {self.csv_path.name}")

    def obstacles(self):
        """지금 피해야 할 장애물 목록"""
        return (self.map.obstacles if USE_VIRTUAL else []) + SIM_OBSTACLES

    def build(self):
        m = self.map
        saved = m.obstacles
        m.obstacles = self.obstacles()
        self.grid = build_grid(m)
        m.obstacles = saved

    def plan(self, pos):
        """현재 위치에서 목적지까지 A* + 다듬기"""
        self.build()
        start = nearest_free(self.grid, pos)
        if start is None:
            print(
                f"[계획] 실패: 주변 {FREE_SEARCH} 안에 빈 칸이 없어요 ({pos[0]:.1f}, {pos[1]:.1f})"
            )
            self.wps = []
            return
        if start != pos:
            print(
                f"[계획] 현재 위치가 안전 여유 안 -> 가까운 빈 칸 ({start[0]:.1f}, {start[1]:.1f})에서 출발"
            )
        r = astar(self.grid, start, self.goal)
        if not r.found:
            print(f"[계획] 실패: {r.message}")
            self.wps = []
            return
        self.wps = smooth_path(self.grid, r.cells, start, self.goal)
        if start != pos:
            self.wps.insert(0, pos)  # 실제 위치 -> 빈 칸 -> ... 순서로
        self.wp_idx = 1
        self.need_plan = False
        self.replans += 1
        print(
            f"[계획 #{self.replans}] 장애물 {len(self.obstacles())}개 / 경로점 {len(self.wps)}개 / "
            f"길이 {path_length(self.wps):.1f} / {r.elapsed_ms:.0f} ms"
        )
        for i, p in enumerate(self.wps):
            print(f"   WP{i}: ({p[0]:.1f}, {p[1]:.1f})")

    def turn_at(self, i):
        if i <= 0 or i >= len(self.wps) - 1:
            return 0.0
        return abs(
            adiff(bearing(self.wps[i], self.wps[i + 1]), bearing(self.wps[i - 1], self.wps[i]))
        )

    def save_plot(self, t):
        m = self.map
        saved = m.obstacles
        m.obstacles = self.obstacles()
        fig, ax = viz.new_figure(
            f"{TEST_LABEL}: 집 {len(SIM_OBSTACLES)}개 / 실제 {path_length(self.trail):.1f} / "
            f"{t:.1f}초 / 충돌 {len(self.collisions)}회 / 재계획 {self.replans}회"
        )
        viz.draw_map(ax, m, self.grid, show_checkpoints=False)
        viz.draw_path(ax, self.wps, label="마지막 계획 경로", numbered=True)
        viz.draw_path(ax, self.trail, color="#dc2626", label="실제 주행", lw=1.5, marker=None)
        ax.legend(loc="upper left", fontsize=8)
        m.obstacles = saved
        out = viz.save(fig, self.png_path)
        print(f"[저장] {out.name}, {self.csv_path.name}")


S = State()


# ---------------- 시뮬레이터 엔드포인트 ----------------
@app.route("/init", methods=["GET"])
def init():
    """Restart 때 호출: 주행 상태만 초기화 (시뮬레이터 장애물은 유지)"""
    global S
    S = State()
    sx, sz = S.map.start
    print(
        f"[init] 출발점 ({sx}, {sz}) / 목적지 {S.goal} / 시뮬레이터 장애물 {len(SIM_OBSTACLES)}개 / "
        f"가상 장애물 {'사용' if USE_VIRTUAL else '안 씀'}"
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


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/info", methods=["POST"])
def info():
    return jsonify({"status": "success", "control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    """시뮬레이터 장애물 전체 목록 수신 -> 보관 + 다음 틱에 다시 계획"""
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
    S.need_plan = True
    print(f"[장애물] {len(SIM_OBSTACLES)}개 수신 -> 다시 계획")
    for o in SIM_OBSTACLES:
        print(f"   {o.name}: x {o.x_min:.1f}~{o.x_max:.1f}, z {o.z_min:.1f}~{o.z_max:.1f}")
    return jsonify({"status": "success", "message": "Obstacle data received"})


@app.route("/set_destination", methods=["POST"])
def set_destination():
    """시뮬레이터에서 목적지를 찍으면 그곳으로 다시 계획"""
    data = request.get_json(silent=True) or {}
    try:
        x, y, z = [float(v) for v in str(data["destination"]).split(",")]
    except Exception:  # noqa: BLE001
        return jsonify({"status": "ERROR", "message": "destination 형식은 'x,y,z'"}), 400
    S.goal = (x, z)
    S.need_plan = True
    S.done = False
    print(f"[목적지] ({x:.1f}, {z:.1f}) 로 변경 -> 다시 계획")
    return jsonify({"status": "OK", "destination": {"x": x, "y": y, "z": z}})


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    return jsonify({"status": "OK", "message": "Bullet impact data received"})


@app.route("/collision", methods=["POST"])
def collision():
    """충돌 = 실패 신호. 이름과 위치 기록"""
    data = request.get_json(silent=True) or {}
    name = data.get("objectName")
    S.collisions.append(name)
    print(f"[충돌 ❌ {len(S.collisions)}회] {name} at {data.get('position')}")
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

    # 1) 차체 방향 추정: 직진 중이면 이동 방향으로 offset 보정
    if S.prev_pos is not None and not S.prev_turning and math.dist(pos, S.prev_pos) > 0.8:
        motion = bearing(S.prev_pos, pos)
        S.offset += 0.3 * adiff(motion, turret_x + S.offset)
    S.prev_pos = pos
    heading = (turret_x + S.offset) % 360

    # 2) 계획 (처음, 장애물이 바뀌었을 때, 목적지가 바뀌었을 때)
    if S.need_plan:
        S.plan(pos)
    if not S.wps or S.done:
        return jsonify(cmd("STOP", 1.0))
    if S.csv_path is None:
        S.open_log()

    # 3) 경로점 진행: 가까이 왔거나, 이미 지나쳤으면 다음 경로점으로
    while S.wp_idx < len(S.wps) - 1 and (
        math.dist(pos, S.wps[S.wp_idx]) < WP_REACH
        or passed(pos, S.wps[S.wp_idx - 1], S.wps[S.wp_idx])
    ):
        S.wp_idx += 1
    last = len(S.wps) - 1
    if S.wp_idx == last and (
        math.dist(pos, S.wps[last]) < GOAL_REACH or passed(pos, S.wps[last - 1], S.wps[last])
    ):
        S.done = True
        result = (
            "성공 ✅"
            if not S.collisions
            else f"실패 ❌ (충돌 {len(S.collisions)}회: {', '.join(map(str, S.collisions))})"
        )
        print(
            f"[도착] {t:.1f}초 / 위치 ({pos[0]:.1f}, {pos[1]:.1f}) / U턴 {S.uturns}회 / "
            f"재계획 {S.replans}회 / {result}"
        )
        S.save_plot(t)
        return jsonify(cmd("STOP", 1.0))

    target = S.wps[S.wp_idx]
    err = adiff(bearing(pos, target), heading)
    dist = math.dist(pos, target)
    if abs(err) > 120:
        S.uturns += 1

    # 4) 명령: 많이 틀어졌으면 멈춰서 회전, 아니면 전진하며 조금씩 조향
    if abs(err) > PIVOT_DEG:
        w = min(1.0, max(0.15, abs(err) / (PIVOT_RATE * TICK_SEC)))
        ad = "D" if err * TURN_SIGN > 0 else "A"
        out = cmd("STOP", 1.0, ad, w)
        S.prev_turning = True
    else:
        sharp = S.turn_at(S.wp_idx) >= SHARP_TURN
        ws_w = (
            SLOW_W
            if (sharp and dist < SLOW_DIST) or (S.wp_idx == last and dist < SLOW_DIST)
            else 1.0
        )
        if abs(err) < 3.0:
            out = cmd("W", ws_w)
            S.prev_turning = False
        else:
            ad = "D" if err * TURN_SIGN > 0 else "A"
            out = cmd("W", ws_w, ad, min(0.6, abs(err) / 30.0))
            S.prev_turning = True

    with open(S.csv_path, "a", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerow(
            [
                round(t, 2),
                round(pos[0], 2),
                round(pos[1], 2),
                round(turret_x, 1),
                round(heading, 1),
                round(S.offset, 1),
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
        f"[{t:6.1f}s] 위치 ({pos[0]:6.1f},{pos[1]:6.1f}) 방향 {heading:5.1f}° -> WP{S.wp_idx} "
        f"오차 {err:+6.1f}° 거리 {dist:5.1f} | {out['moveWS']['command']}{out['moveWS']['weight']:.1f} "
        f"{out['moveAD']['command']}"
    )
    return jsonify(out)


if __name__ == "__main__":
    print(
        f"[M1 시뮬레이터 시험] {TEST_LABEL} / 포트 {PORT} / 목적지 {S.goal} / "
        f"가상 장애물 {'사용' if USE_VIRTUAL else '안 씀'}"
    )
    print("  시뮬레이터: Request Port 5000 -> 집 배치 -> Run -> Restart")
    app.run(host="0.0.0.0", port=PORT, threaded=False)
