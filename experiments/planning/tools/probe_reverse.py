# ============================================================
# 셀34: experiments/planning/tools/probe_reverse.py  (후진(S) 실측 서버, Simulation 모드)
#  - 왜 필요한가
#      1) 숨는 자리가 바로 뒤에 있으면 '제자리 회전 144° 후 전진'보다 '그대로 후진'이 훨씬 빠름
#         (셀33 시험: 회전하는 5초 동안 적에게 노출)
#      2) 그런데 후진은 아무것도 모름 -> 모르고 넣으면 예상 도착 시간이 틀림 (M2 때 겪은 문제)
#         -> 최고 속도 / 가속 / 멈추는 거리 / 차체 방향 유지 여부를 먼저 잼
#  - 시험 순서 (시간표, 시작 후 초)
#      0~2   정지
#      2~10  후진 8초 (S, weight 1)      -> 최고 속도, 가속
#      10~13 STOP                          -> 멈추는 거리·시간
#      13~15 후진 2초 (짧게)              -> 숨는 자리처럼 '짧은 후진' 실제 이동 거리
#      15~18 STOP
#      18~   정지 (끝, 요약 출력)
#  - 위치: 우리 (120, 200)에서 북쪽(0°)을 보고 시작 -> 후진하면 남쪽으로 내려감 (근거리 맵에서 남쪽이 비어 있음)
#  - Simulation 모드라 /info 값(playerSpeed, playerBodyX)이 정확함 -> 위치 변화로 잰 속도와 같이 기록
#  - 결과: logs/probe/19_probe_reverse.csv + 화면 요약
#  - 실행: python -m experiments.planning.tools.probe_reverse  -> 시뮬레이터 Simulation 모드, Load Map(near_map.map) -> Start
# ============================================================
import csv
import logging
import math
import time
from pathlib import Path

from flask import Flask, jsonify, request

BLUE_START = (120.0, 10.0, 200.0)  # 우리 (x, y, z)
RED_START = (20.0, 10.0, 280.0)  # 적 (멀리, 시험에 방해 안 되게)
SCHEDULE = [  # (끝나는 시각, 단계 이름, moveWS 명령)
    (2.0, "정지", "STOP"),
    (10.0, "후진8초", "S"),
    (13.0, "정지1", "STOP"),
    (15.0, "후진2초", "S"),
    (18.0, "정지2", "STOP"),
]

LOG_DIR = Path("logs") / "probe"
LOG_DIR.mkdir(parents=True, exist_ok=True)
LOG_PATH = LOG_DIR / "19_probe_reverse.csv"

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)
st = {"t0": None, "rows": [], "done": False, "last_phase": None}
csv_file = open(LOG_PATH, "w", newline="", encoding="utf-8-sig")  # noqa: SIM115
writer = csv.writer(csv_file)
writer.writerow(["t", "phase", "x", "z", "info_speed", "body", "calc_speed"])


def _phase(t):
    for end, name, cmd in SCHEDULE:
        if t < end:
            return name, cmd
    return "끝", "STOP"


def _bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def _summary():
    """단계별 요약 (rows: (t, phase, x, z, info_speed, body, calc_speed))"""
    rows = st["rows"]
    by = {}
    for r in rows:
        by.setdefault(r[1], []).append(r)
    print("\n================ 후진 실측 요약 ================")
    r8 = by.get("후진8초", [])
    if len(r8) >= 2:
        sp = [abs(r[4]) for r in r8 if r[4] is not None]
        vmax = max(sp) if sp else 0.0
        t_start = r8[0][0]
        t90 = next(
            (r[0] - t_start for r in r8 if r[4] is not None and abs(r[4]) >= 0.9 * vmax), None
        )
        early = [r for r in r8 if r[0] - t_start <= 2.0 and r[4] is not None]
        acc = (
            (abs(early[-1][4]) - abs(early[0][4])) / max(early[-1][0] - early[0][0], 1e-3)
            if len(early) >= 2
            else None
        )
        dist = math.dist((r8[0][2], r8[0][3]), (r8[-1][2], r8[-1][3]))
        move_dir = _bearing((r8[0][2], r8[0][3]), (r8[-1][2], r8[-1][3]))
        body = r8[-1][5]
        print(f"1) 후진 최고 속도   : {vmax:.2f}  (전진 19.3)")
        print(
            f"2) 최고의 90% 도달  : {t90 if t90 is None else round(t90, 2)}초 / 처음 2초 가속 {acc if acc is None else round(acc, 2)}  (전진 2.3)"
        )
        print(f"3) 8초 동안 이동    : {dist:.1f}")
        print(
            f"4) 방향 확인        : 움직인 방향 {move_dir:.0f}° / 차체 {body if body is None else round(body, 1)}° "
            f"(후진이면 차체 + 180° 쪽으로 움직여야 함)"
        )
    s1 = by.get("정지1", [])
    if s1 and r8:
        v0 = abs(r8[-1][4] or 0.0)
        stop_d = math.dist((r8[-1][2], r8[-1][3]), (s1[-1][2], s1[-1][3]))
        t_stop = next((r[0] - s1[0][0] for r in s1 if r[4] is not None and abs(r[4]) < 0.3), None)
        print(
            f"5) STOP 후 멈춤     : 속도 {v0:.1f}에서 {stop_d:.2f} 더 가고 {t_stop if t_stop is None else round(t_stop, 2)}초 만에 멈춤 "
            f"(전진 기준 v²/80 = {v0 * v0 / 80:.2f})"
        )
    r2 = by.get("후진2초", [])
    s2 = by.get("정지2", [])
    if r2 and s2:
        d2 = math.dist((r2[0][2], r2[0][3]), (s2[-1][2], s2[-1][3]))
        print(
            f"6) 짧은 후진 2초    : 멈출 때까지 총 {d2:.2f} 이동  (숨는 자리 4m 후진에 몇 초 걸리는지 판단용)"
        )
    print(f"[저장] {LOG_PATH}")
    print("================================================\n")


@app.route("/init", methods=["GET"])
def init():
    st.update(t0=None, rows=[], done=False, last_phase=None)
    print(f"[init] 우리 {BLUE_START[0::2]} 북쪽 시작 / 후진 시험 시작")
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
            "logMode": True,
            "stereoCameraMode": False,
            "enemyTracking": False,
            "saveSnapshot": False,
            "saveLog": False,
            "saveLidarData": False,
            "lux": 30000,
            "destoryObstaclesOnHit": False,
        }
    )


@app.route("/get_action", methods=["POST"])
def get_action():
    now = time.time()
    if st["t0"] is None:
        st["t0"] = now
    name, cmd = _phase(now - st["t0"])
    if name != st["last_phase"]:
        st["last_phase"] = name
        print(f"[{now - st['t0']:5.1f}초] 단계: {name} ({cmd})")
    return jsonify(
        {
            "moveWS": {"command": cmd, "weight": 1.0},
            "moveAD": {"command": "", "weight": 0.0},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


@app.route("/info", methods=["POST"])
def info():
    d = request.get_json(force=True, silent=True) or {}
    if st["t0"] is None:
        return jsonify({"status": "success", "control": ""})
    t = time.time() - st["t0"]
    name, _ = _phase(t)
    try:
        x, z = float(d["playerPos"]["x"]), float(d["playerPos"]["z"])
    except (KeyError, TypeError, ValueError):
        return jsonify({"status": "success", "control": ""})
    sp = d.get("playerSpeed")
    sp = float(sp) if sp is not None else None
    body = d.get("playerBodyX")
    body = float(body) if body is not None else None
    calc = None
    if st["rows"]:
        p = st["rows"][-1]
        calc = math.dist((p[2], p[3]), (x, z)) / max(t - p[0], 1e-3)
    st["rows"].append((t, name, x, z, sp, body, calc))
    writer.writerow(
        [
            f"{t:.2f}",
            name,
            f"{x:.2f}",
            f"{z:.2f}",
            sp,
            body,
            None if calc is None else f"{calc:.2f}",
        ]
    )
    csv_file.flush()
    print(
        f"   {t:5.1f}초 {name:5s} 위치 ({x:.1f}, {z:.1f}) 속도(info) {sp} / 위치로 잰 속도 "
        f"{'-' if calc is None else f'{calc:.2f}'} / 차체 {body}"
    )
    if name == "끝" and not st["done"]:
        st["done"] = True
        _summary()
    return jsonify({"status": "success", "control": ""})


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@app.route("/update_obstacle", methods=["POST"])
@app.route("/collision", methods=["POST"])
@app.route("/update_bullet", methods=["POST"])
@app.route("/set_destination", methods=["POST"])
@app.route("/detect", methods=["POST"])
@app.route("/stereo_image", methods=["POST"])
def ignore():
    return jsonify({"status": "success"})


if __name__ == "__main__":
    print(f"[후진 실측] Simulation 모드 / 포트 5000 / 기록 {LOG_PATH}")
    print(
        "  시뮬레이터: Mode = Simulation -> Load Map(near_map.map) -> Start -> 약 20초 후 요약이 나오면 Ctrl+C"
    )
    try:
        app.run(host="0.0.0.0", port=5000)
    finally:
        csv_file.close()
