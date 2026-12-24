# ============================================================
# 셀23-6: experiments/planning/tools/probe_near.py  (근거리 배치 확인 서버, Versus 모드용)
#  - 왜 필요한가
#      근거리 시험 시작 상태(우리 (120,10) / 적 (180,75) / 적 포신 목표 각도)가 맞는지 자동으로 확인
#  - 23-2에서 바뀐 점 (Versus 모드 시험 결과 반영)
#      1) Versus 모드에선 /info 값이 기본값으로 고정됨 (우리 (59.3,27.2) / 적 (135.5,276.9) / 적 포신 180°)
#         -> 화면으로 보면 실제 위치는 /init대로 들어가 있음 -> /info는 안 믿음
#      2) 우리 위치·포신: /get_action 요청에 같이 오는 position, turret 값으로 읽음 (적 서버와 같은 방식)
#      3) 적 정답지: 적 서버(5100)의 /state에서 읽음 (적이 시뮬레이터에게 직접 받은 자기 위치·포신)
#      4) /start에 "start"로 답함 -> 일시정지돼도 1초 안에 다시 시작 (API 문서: 일시정지 중 1초마다 /start를 부름)
#      5) "POST ... 200" 줄 숨김
#  - 순서: 적 서버(5100) 켜기 -> 이 서버(5000) 켜기 -> 시뮬레이터 Versus 모드, Load Map(near_map.map) -> Start
#  - 실행: python -m experiments.planning.tools.probe_near
# ============================================================
import csv
import json
import logging
import math
import time
import urllib.request
from pathlib import Path

from flask import Flask, jsonify, request

# ---------------- 이번 시험 설정 ----------------
TEST_LABEL = "불리"  # "유리" / "불리" / "애매" (기록 파일 이름용, 목표 각도는 적 서버 실행 숫자)
BLUE_START = (120.0, 10.0, 10.0)  # 우리 (x, y, z)
RED_START = (180.0, 10.0, 75.0)  # 적   (x, y, z)
ENEMY_STATE_URL = "http://127.0.0.1:5100/state"
POS_TOL = 1.0  # 위치 허용 오차
YAW_TOL = 2.0  # 포신 각도 허용 오차 (°)
PRINT_SEC = 2.0  # 화면 출력 간격 (초)

LOG_DIR = Path("logs") / "probe"
LOG_DIR.mkdir(parents=True, exist_ok=True)
LOG_PATH = LOG_DIR / f"17_probe_versus_{TEST_LABEL}.csv"

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)  # "POST ... 200" 줄 숨김
state = {"t0": None, "last_print": 0.0, "n_act": 0, "n_info": 0}
csv_file = open(LOG_PATH, "w", newline="", encoding="utf-8-sig")  # noqa: SIM115
writer = csv.writer(csv_file)
writer.writerow(["t", "px", "pz", "turret", "ex", "ez", "e_turret", "e_target", "e_phase"])


def _adiff(a, b):
    """a - b 를 -180~180 으로"""
    return (a - b + 180) % 360 - 180


def _ok(flag):
    return "OK" if flag else "차이"


def enemy_truth():
    """적 서버의 정답지 읽기 (적 서버가 꺼져 있으면 None)"""
    try:
        with urllib.request.urlopen(ENEMY_STATE_URL, timeout=0.3) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:  # noqa: BLE001
        return None


# ---------------- 시뮬레이터가 부르는 주소들 ----------------
@app.route("/init", methods=["GET"])
def init():
    """에피소드 시작 설정: 위치 (Versus 모드에서도 적용됨), 장애물 안 부서짐"""
    state["t0"] = None
    print(f"[init] 경우 '{TEST_LABEL}' / 우리 {BLUE_START[0::2]} / 적 {RED_START[0::2]}")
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
    """우리 위치·포신은 여기서 읽음 (Versus 모드에서 /info는 기본값 고정) / 계속 정지"""
    d = request.get_json(force=True, silent=True) or {}
    now = time.time()
    if state["t0"] is None:
        state["t0"] = now
    t = now - state["t0"]
    state["n_act"] += 1
    try:
        p = (float(d["position"]["x"]), float(d["position"]["z"]))
        tur = float(d["turret"]["x"]) % 360
    except (KeyError, TypeError, ValueError):
        p, tur = None, None

    if now - state["last_print"] >= PRINT_SEC:
        state["last_print"] = now
        e = enemy_truth()
        ep = None if not e or e.get("x") is None else (e["x"], e["z"])
        et, tgt = (None, None) if not e else (e.get("turret_yaw"), e.get("target_turret"))
        writer.writerow(
            [
                f"{t:.2f}",
                *(p or ("", "")),
                tur,
                *(ep or ("", "")),
                et,
                tgt,
                None if not e else e.get("phase"),
            ]
        )
        csv_file.flush()
        p_ok = p is not None and math.dist(p, BLUE_START[0::2]) <= POS_TOL
        e_ok = ep is not None and math.dist(ep, RED_START[0::2]) <= POS_TOL
        y_ok = et is not None and tgt is not None and abs(_adiff(et, tgt)) <= YAW_TOL
        ps = f"({p[0]:.1f}, {p[1]:.1f})" if p else "없음"
        es = f"({ep[0]:.1f}, {ep[1]:.1f})" if ep else "없음(적 서버 꺼짐?)"
        ets = f"{et:.1f}°" if et is not None else "없음"
        tgs = f"{tgt:.0f}°" if tgt is not None else "?"
        print(
            f"[{t:5.1f}초] 우리 {ps} {_ok(p_ok)} 포신 {tur if tur is None else round(tur, 1)}° | "
            f"적(정답지) {es} {_ok(e_ok)} 포신 {ets} (목표 {tgs}) {_ok(y_ok)} | "
            f"적 단계 {None if not e else e.get('phase')}"
        )
    return jsonify(
        {
            "moveWS": {"command": "STOP", "weight": 1.0},
            "moveAD": {"command": "", "weight": 0.0},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


@app.route("/info", methods=["POST"])
def info():
    """Versus 모드에선 값이 기본값으로 고정이라 받기만 함"""
    state["n_info"] += 1
    return jsonify({"status": "success", "control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    d = request.get_json(force=True, silent=True) or {}
    obs = d.get("obstacles", d if isinstance(d, list) else [])
    print(f"[장애물] {len(obs) if isinstance(obs, list) else '?'}개 수신 (근거리 맵이면 55개)")
    return jsonify({"status": "success"})


@app.route("/start", methods=["GET"])
def start():
    """일시정지 중 시뮬레이터가 1초마다 물어봄 -> "start"로 답하면 다시 시작 (API 문서)"""
    return jsonify({"control": "start"})


@app.route("/collision", methods=["POST"])
@app.route("/update_bullet", methods=["POST"])
@app.route("/set_destination", methods=["POST"])
@app.route("/detect", methods=["POST"])
@app.route("/stereo_image", methods=["POST"])
def ignore():
    """이번 확인에선 안 쓰는 주소: 받기만 함"""
    return jsonify({"status": "success"})


if __name__ == "__main__":
    print(f"[근거리 배치 확인 / Versus] 경우 '{TEST_LABEL}' / 기록 {LOG_PATH}")
    print(f"  적 정답지: {ENEMY_STATE_URL} (적 서버를 먼저 켜 두기)")
    try:
        app.run(host="0.0.0.0", port=5000)
    finally:
        csv_file.close()
        print(f"[끝] /get_action {state['n_act']}회 / /info {state['n_info']}회 / 저장 {LOG_PATH}")
