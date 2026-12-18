# ============================================================
# 셀23-1: experiments/planning/tools/probe_info.py  (/info 값 확인용 서버)
#  - 목적: 시뮬레이터가 보내는 /info 안의 값이 무엇을 뜻하는지 직접 확인
#      1) playerBodyX/Y/Z 중 어느 값이 차체 '방향'(좌우 회전)인지, 단위(도)와 회전 방향
#      2) 0°가 어느 쪽(+z 북쪽?)인지  -> 직진할 때 실제 이동 방향과 비교
#      3) 포탑만 돌릴 때 차체 방향 값이 그대로인지
#      4) /info가 얼마나 자주 오는지, Simulation 모드에서 적 값(enemyPos, enemyTurret 등)이 채워지는지
#  - 수정(23-1): 첫 시험에서 /info가 한 번도 안 옴
#      -> /init의 logMode를 True로 (시뮬레이터가 logMode일 때만 /info를 보내는 것으로 추정)
#      -> 시뮬레이터가 어떤 주소를 몇 번 부르는지 5초마다 출력 (다른 이름으로 오는지 확인)
#  - 동작: 전차를 정해진 순서대로 자동으로 움직임 (키보드 조작 필요 없음)
#  - 저장: logs/probe/날짜_probe_info_번호.csv (+ 첫 /info 원본 json)
#  - 실행: python -m experiments.planning.tools.probe_info
#          시뮬레이터: Request Port 5000 -> Run -> Restart
# ============================================================
import csv
import json
import math
import time
import logging
from collections import Counter
from datetime import datetime

from flask import Flask, request, jsonify

from tank_autonomy.decide.planning.common.config import LOGS_DIR

PORT = 5000
BLUE_START = (60.0, 10.0, 60.0)  # 우리 전차 시작 (x, y, z)
RED_START = (150.0, 10.0, 150.0)  # 적 전차 시작 (x, y, z)
PRINT_EVERY = 0.5  # /info 출력 간격 (초)
ROUTE_REPORT_EVERY = 5.0  # 주소별 호출 횟수 출력 간격 (초)
LOG_MODE = True  # [23-1] /info를 받으려면 켜야 하는 것으로 추정

# (시작초, 끝초, 이름, 전후 명령, 전후 세기, 좌우 명령, 좌우 세기, 포탑좌우 명령, 포탑 세기)
PHASES = [
    (0.0, 2.0, "정지", "STOP", 1.0, "", 0.0, "", 0.0),
    (2.0, 11.0, "제자리 오른쪽 회전", "STOP", 1.0, "D", 1.0, "", 0.0),
    (11.0, 13.0, "정지", "STOP", 1.0, "", 0.0, "", 0.0),
    (13.0, 18.0, "직진", "W", 1.0, "", 0.0, "", 0.0),
    (18.0, 20.0, "정지", "STOP", 1.0, "", 0.0, "", 0.0),
    (20.0, 26.0, "포탑만 오른쪽 회전", "STOP", 1.0, "", 0.0, "E", 1.0),
    (26.0, 9999.0, "정지(끝)", "STOP", 1.0, "", 0.0, "", 0.0),
]

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)

ROUTE_COUNT = Counter()  # [23-1] 주소별 호출 횟수
ROUTE_LAST_REPORT = [time.time()]


@app.before_request
def count_route():
    """[23-1] 시뮬레이터가 부르는 모든 주소를 세고, 5초마다 출력"""
    ROUTE_COUNT[f"{request.method} {request.path}"] += 1
    now = time.time()
    if now - ROUTE_LAST_REPORT[0] >= ROUTE_REPORT_EVERY:
        ROUTE_LAST_REPORT[0] = now
        print(f"  [주소 호출 횟수] {dict(ROUTE_COUNT)}")


class Probe:
    """시험 한 번의 상태"""

    def __init__(self):
        self.t0 = None  # 첫 /get_action 시각 (동작 시작 기준)
        self.info_count = 0
        self.info_times = []  # /info 받은 시각들 (주기 계산용)
        self.last_print = -99.0
        self.prev_pos = None  # 직진 때 실제 이동 방향 계산용
        self.csv_path = None
        self.raw_saved = False
        self.phase_name = "대기"
        self.last_turret_ga = None  # /get_action으로 받은 포탑 x (비교용)

    def elapsed(self):
        return 0.0 if self.t0 is None else time.time() - self.t0

    def open_csv(self):
        folder = LOGS_DIR / "probe"
        folder.mkdir(parents=True, exist_ok=True)
        day = datetime.now().day
        n = 1
        while (folder / f"{day:02d}_probe_info_{n:02d}.csv").exists():
            n += 1
        self.csv_path = folder / f"{day:02d}_probe_info_{n:02d}.csv"
        with open(self.csv_path, "w", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(
                [
                    "시간(초)",
                    "동작",
                    "x",
                    "z",
                    "이동방향(위치기준)",
                    "playerBodyX",
                    "playerBodyY",
                    "playerBodyZ",
                    "playerTurretX",
                    "playerTurretY",
                    "get_action_turret_x",
                    "playerSpeed",
                    "enemyX",
                    "enemyZ",
                    "enemyBodyX",
                    "enemyBodyY",
                    "enemyBodyZ",
                    "enemyTurretX",
                    "enemyTurretY",
                    "enemySpeed",
                    "distance",
                ]
            )
        print(f"[기록] {self.csv_path}")


P = Probe()


def current_phase(t):
    for ph in PHASES:
        if ph[0] <= t < ph[1]:
            return ph
    return PHASES[-1]


def g(d, k, default=None):
    """dict에서 값 꺼내기 (없으면 default)"""
    return d.get(k, default)


# ---------------- 시뮬레이터 엔드포인트 ----------------
@app.route("/init", methods=["GET"])
def init():
    global P
    P = Probe()
    ROUTE_COUNT.clear()
    print(
        f"[init] 우리 전차 {BLUE_START[0], BLUE_START[2]} / 적 전차 {RED_START[0], RED_START[2]} / logMode {LOG_MODE}"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": BLUE_START[0],
            "blStartY": BLUE_START[1],
            "blStartZ": BLUE_START[2],
            "rdStartX": RED_START[0],
            "rdStartY": RED_START[1],
            "rdStartZ": RED_START[2],
            "trackingMode": True,
            "detectMode": False,
            "logMode": LOG_MODE,
            "stereoCameraMode": False,
            "enemyTracking": False,
            "saveSnapshot": False,
            "saveLog": False,
            "saveLidarData": False,
            "lux": 30000,
            "destoryObstaclesOnHit": False,
        }
    )


@app.route("/info", methods=["POST"])
def info():
    data = request.get_json(silent=True) or {}
    now = time.time()
    P.info_count += 1
    P.info_times.append(now)

    # 첫 /info는 원본 그대로 저장 (lidarPoints는 너무 커서 개수만)
    if not P.raw_saved and P.csv_path is not None:
        raw = dict(data)
        if "lidarPoints" in raw:
            raw["lidarPoints"] = f"<{len(raw['lidarPoints'])}개 생략>"
        with open(P.csv_path.with_suffix(".json"), "w", encoding="utf-8") as f:
            json.dump(raw, f, ensure_ascii=False, indent=2)
        P.raw_saved = True
        print(
            f"[원본 저장] {P.csv_path.with_suffix('.json').name}  (들어온 키: {', '.join(raw.keys())})"
        )

    t = P.elapsed()
    pp = g(data, "playerPos", {}) or {}
    ep = g(data, "enemyPos", {}) or {}
    pos = (float(pp.get("x", 0)), float(pp.get("z", 0)))

    # 위치 변화로 본 실제 이동 방향 (0° = +z, 시계방향) - 0.3 이상 움직였을 때만
    move_dir = ""
    if P.prev_pos is not None and math.dist(pos, P.prev_pos) > 0.3:
        move_dir = round(
            math.degrees(math.atan2(pos[0] - P.prev_pos[0], pos[1] - P.prev_pos[1])) % 360, 1
        )
    P.prev_pos = pos

    row = [
        round(t, 2),
        P.phase_name,
        round(pos[0], 2),
        round(pos[1], 2),
        move_dir,
        g(data, "playerBodyX"),
        g(data, "playerBodyY"),
        g(data, "playerBodyZ"),
        g(data, "playerTurretX"),
        g(data, "playerTurretY"),
        P.last_turret_ga,
        g(data, "playerSpeed"),
        ep.get("x"),
        ep.get("z"),
        g(data, "enemyBodyX"),
        g(data, "enemyBodyY"),
        g(data, "enemyBodyZ"),
        g(data, "enemyTurretX"),
        g(data, "enemyTurretY"),
        g(data, "enemySpeed"),
        g(data, "distance"),
    ]
    if P.csv_path is not None:
        with open(P.csv_path, "a", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow(row)

    # 화면 출력은 PRINT_EVERY초마다
    if t - P.last_print >= PRINT_EVERY:
        P.last_print = t
        gap = ""
        if len(P.info_times) >= 2:
            gap = f"{(P.info_times[-1] - P.info_times[-2]) * 1000:.0f}ms"
        print(
            f"[{t:5.1f}s {P.phase_name:9s}] 위치({pos[0]:6.1f},{pos[1]:6.1f}) 이동방향 {str(move_dir):>6} | "
            f"Body X {g(data, 'playerBodyX')} Y {g(data, 'playerBodyY')} Z {g(data, 'playerBodyZ')} | "
            f"Turret X {g(data, 'playerTurretX')} (get_action {P.last_turret_ga}) | "
            f"속도 {g(data, 'playerSpeed')} | 적 ({ep.get('x')}, {ep.get('z')}) "
            f"적Body Y {g(data, 'enemyBodyY')} 적Turret X {g(data, 'enemyTurretX')} | 거리 {g(data, 'distance')} | "
            f"/info 간격 {gap}"
        )
    return jsonify({"status": "success", "message": "Data received", "control": ""})


@app.route("/get_action", methods=["POST"])
def get_action():
    data = request.get_json(silent=True) or {}
    if P.t0 is None:
        P.t0 = time.time()
        P.open_csv()
    P.last_turret_ga = (data.get("turret") or {}).get("x")
    ph = current_phase(P.elapsed())
    if ph[2] != P.phase_name:
        print(f"\n===== {ph[0]:.0f}초: {ph[2]} =====  (지금까지 /info {P.info_count}회)")
        P.phase_name = ph[2]
    _, _, _, ws, ws_w, ad, ad_w, qe, qe_w = ph
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": ws_w},
            "moveAD": {"command": ad, "weight": ad_w},
            "turretQE": {"command": qe, "weight": qe_w},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


# 나머지 엔드포인트는 응답만 (시뮬레이터가 호출해도 에러 안 나게)
@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    return jsonify({"status": "success", "message": "Obstacle data received"})


@app.route("/set_destination", methods=["POST"])
def set_destination():
    return jsonify({"status": "OK", "message": "ok"})


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    return jsonify({"status": "OK", "message": "ok"})


@app.route("/collision", methods=["POST"])
def collision():
    return jsonify({"status": "success", "message": "ok"})


@app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"result": "success"})


if __name__ == "__main__":
    print(f"[/info 확인 서버] 포트 {PORT} / logMode {LOG_MODE}")
    print(
        "  동작: 정지 -> 제자리 오른쪽 회전(9초) -> 정지 -> 직진(5초) -> 정지 -> 포탑만 오른쪽 회전(6초) -> 정지"
    )
    print("  시뮬레이터: Request Port 5000 -> Run -> Restart  (약 30초 뒤 Ctrl+C로 종료)")
    app.run(host="0.0.0.0", port=PORT, threaded=False)
