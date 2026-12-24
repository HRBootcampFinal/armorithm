# ============================================================
# stage2_player.py : 2단계 아군 서버 (포트 5000)  [수정판]
#  - 우리 전차는 제자리 정지 (적의 표적 역할)
#  - /info를 기록하고, 적 서버가 읽어 갈 수 있게 /state로 공개
#  - [추가] /get_action 요청이 우리 전차 것인지 적 전차 것인지 위치로 구분
#           적 전차 요청이면 적 서버(5100)로 넘겨서 그 답을 돌려줌
#  - [추가] 모든 /get_action을 CSV로 기록 + 10초마다 개수 출력
# ============================================================
import csv
import math
import os
import threading
import time

import requests
from flask import Flask, jsonify, request

# ---------- 저장 경로 ----------
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)

ENEMY_SERVER_URL = "http://127.0.0.1:5100/get_action"  # 적 요청을 넘겨줄 곳

# ---------- 공유 상태 ----------
STATE = {
    "run_id": None,
    "info_log": None,  # 이번 실행의 /info 기록 파일
    "bullet_log": None,  # 이번 실행의 탄착 기록 파일
    "action_log": None,  # 이번 실행의 /get_action 기록 파일
    "latest": None,  # 가장 최근 /info 요약 (적 서버가 /state로 읽어 감)
    "last_health": None,  # 피격 감지용 직전 체력
    "count": {"player": 0, "enemy": 0, "unknown": 0},  # 요청 개수
    "last_report": time.time(),
}
LOCK = threading.Lock()

STOP_ACTION = {
    "moveWS": {"command": "STOP", "weight": 1.0},
    "moveAD": {"command": "", "weight": 0.0},
    "turretQE": {"command": "", "weight": 0.0},
    "turretRF": {"command": "", "weight": 0.0},
    "fire": False,
}


def append_csv(path, row: dict):
    """딕셔너리 한 줄을 CSV에 추가 (파일이 없으면 헤더부터 작성)"""
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


def dist2d(a, b):
    return math.hypot(a.get("x", 0) - b.get("x", 0), a.get("z", 0) - b.get("z", 0))


def who_sent(pos, latest):
    """요청 위치가 우리 전차와 적 전차 중 누구에게 더 가까운지로 보낸 쪽을 판단"""
    if latest is None or not pos:
        return "unknown", None, None
    d_player = dist2d(pos, latest["playerPos"])
    d_enemy = dist2d(pos, latest["enemyPos"])
    return ("player" if d_player <= d_enemy else "enemy"), d_player, d_enemy


app = Flask("stage2_player")


@app.route("/init", methods=["GET"])
def init():
    run_id = time.strftime("%Y%m%d_%H%M%S")
    with LOCK:
        STATE["run_id"] = run_id
        STATE["info_log"] = os.path.join(LOG_DIR, f"stage2_info_{run_id}.csv")
        STATE["bullet_log"] = os.path.join(LOG_DIR, f"stage2_bullet_{run_id}.csv")
        STATE["action_log"] = os.path.join(LOG_DIR, f"stage2_getaction_{run_id}.csv")
        STATE["latest"] = None
        STATE["last_health"] = None
        STATE["count"] = {"player": 0, "enemy": 0, "unknown": 0}
    config = {
        "startMode": "start",
        "blStartX": 60,
        "blStartY": 10,
        "blStartZ": 27.23,  # 우리 전차 (표적)
        "rdStartX": 150,
        "rdStartY": 10,
        "rdStartZ": 150,  # 적 전차 출발 위치
        "trackingMode": True,  # 우리 전차는 코드가 조종 (정지 명령)
        "detectMode": False,
        "logMode": True,  # /info 받기
        "stereoCameraMode": False,
        "enemyTracking": False,  # 시뮬레이터 자동 추격은 끔
        "saveSnapshot": False,
        "saveLog": False,
        "saveLidarData": False,
        "lux": 30000,
        "destoryObstaclesOnHit": True,
    }
    print(f"🛠️ /init 전송 (run {run_id})")
    return jsonify(config)


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/info", methods=["POST"])
def info():
    data = request.get_json(force=True) or {}
    pp = data.get("playerPos") or {}
    ep = data.get("enemyPos") or {}
    latest = {
        "time": data.get("time"),
        "distance": data.get("distance"),
        "playerPos": pp,
        "enemyPos": ep,
        "enemyBodyX": data.get("enemyBodyX"),
        "enemyTurretX": data.get("enemyTurretX"),
        "enemyTurretY": data.get("enemyTurretY"),
        "playerHealth": data.get("playerHealth"),
        "enemyHealth": data.get("enemyHealth"),
    }
    with LOCK:
        STATE["latest"] = latest
        path = STATE["info_log"]
        last_h = STATE["last_health"]
        STATE["last_health"] = data.get("playerHealth")

    if path:
        append_csv(
            path,
            {
                "wall": time.time(),
                "sim_time": data.get("time"),
                "distance": data.get("distance"),
                "player_x": pp.get("x"),
                "player_z": pp.get("z"),
                "player_health": data.get("playerHealth"),
                "enemy_x": ep.get("x"),
                "enemy_y": ep.get("y"),
                "enemy_z": ep.get("z"),
                "enemy_speed": data.get("enemySpeed"),
                "enemy_body_x": data.get("enemyBodyX"),
                "enemy_turret_x": data.get("enemyTurretX"),
                "enemy_turret_y": data.get("enemyTurretY"),
                "enemy_health": data.get("enemyHealth"),
            },
        )

    h = data.get("playerHealth")
    if last_h is not None and h is not None and h < last_h:
        print(f"💔 우리 전차 피격! 체력 {last_h} → {h} (sim_t={data.get('time')})")
    return jsonify({"status": "success", "control": ""})


@app.route("/state", methods=["GET"])
def state():
    """적 서버가 우리 위치·적 차체 방향 등을 가져가는 창구"""
    with LOCK:
        latest = STATE["latest"]
    if latest is None:
        return jsonify({"ready": False})
    return jsonify({"ready": True, **latest})


@app.route("/get_action", methods=["POST"])
def get_action():
    data = request.get_json(force=True) or {}
    pos = data.get("position") or {}
    tur = data.get("turret") or {}
    with LOCK:
        latest = STATE["latest"]
        path = STATE["action_log"]
    sender, d_p, d_e = who_sent(pos, latest)

    # 적 요청이면 적 서버로 넘김 (적 서버가 꺼져 있거나 느리면 정지)
    forwarded = False
    if sender == "enemy":
        try:
            reply = requests.post(ENEMY_SERVER_URL, json=data, timeout=0.4).json()
            forwarded = True
        except Exception:  # noqa: BLE001
            reply = STOP_ACTION
    else:
        reply = STOP_ACTION  # 우리 전차는 표적 역할이라 정지

    # 기록
    if path:
        append_csv(
            path,
            {
                "wall": time.time(),
                "sim_time": (latest or {}).get("time"),
                "sender": sender,
                "pos_x": pos.get("x"),
                "pos_z": pos.get("z"),
                "turret_x": tur.get("x"),
                "turret_y": tur.get("y"),
                "dist_to_player": d_p,
                "dist_to_enemy": d_e,
                "forwarded": forwarded,
            },
        )

    # 10초마다 요청 개수 출력
    with LOCK:
        STATE["count"][sender] += 1
        if time.time() - STATE["last_report"] >= 10:
            c = STATE["count"]
            print(
                f"📊 /get_action 누적: 아군 {c['player']} / 적 {c['enemy']} / 판단불가 {c['unknown']}"
            )
            STATE["last_report"] = time.time()
    return jsonify(reply)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    data = request.get_json() or {}
    with LOCK:
        path = STATE["bullet_log"]
        sim_t = (STATE["latest"] or {}).get("time")
    if path:
        append_csv(
            path,
            {
                "wall": time.time(),
                "sim_time": sim_t,
                "x": data.get("x"),
                "y": data.get("y"),
                "z": data.get("z"),
                "hit": data.get("hit"),
            },
        )
    print(f"💥[탄착 → 5000] X={data.get('x')} Z={data.get('z')} hit={data.get('hit')}")
    return jsonify({"status": "OK"})


# 이번 단계에 안 쓰는 endpoint (받기만)
@app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"result": "success"})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    return jsonify({"status": "success"})


@app.route("/collision", methods=["POST"])
def collision():
    return jsonify({"status": "success"})


@app.route("/set_destination", methods=["POST"])
def set_destination():
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print("🚀 2단계 아군 서버 [수정판] 실행 (포트 5000) → 시뮬레이터(Simulation 모드)에서 Restart")
    app.run(host="0.0.0.0", port=5000, threaded=True)
