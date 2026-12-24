# ============================================================
# stage3_player.py : 3단계 아군 서버 (포트 5000)  [3-3 동적 테스트 v3]
#  - 시뮬레이터 Versus 모드에서 사용 (Blue Url = 5000)
#  - 우리 전차 시나리오: 대기 → 집 뒤로 숨기 → 일정 시간 정지 → 원래 자리로 복귀
#  - /update_obstacle 장애물 목록을 저장하고 /state로 적 서버에 공개
#  - Versus 모드의 /info는 시간(time)만 갱신되고 위치·차체 방향은 처음 값에서 멈춰 있음
#    → 위치·차체 방향은 /get_action 요청의 position, turret.x로 계산 (포탑은 절대 안 돌림)
#    → /state로 적에게 주는 우리 위치도 /get_action 값으로 갱신 [v3]
# ============================================================
import csv
import json
import math
import os
import threading
import time

from flask import Flask, jsonify, request

# ---------- 시나리오 설정 ----------
START = (60.0, 27.23)  # 우리 전차 출발 위치 (x, z)
ENEMY_EXPECTED = (110.0, 110.0)  # 적이 멈추는 위치 (적 서버 WAYPOINT와 같게)
START_T = 15.0  # 이 시각(초) 이후 + 장애물이 있으면 숨기 시작
HIDE_SEC = 12.0  # 숨어 있는 시간 (초)
HIDE_BEHIND = 12.0  # 집 중심에서 뒤쪽으로 떨어질 거리 [v3: 9 → 12, 회전 중 충돌 방지]
ARRIVE_DIST = 2.0  # 이 거리 안이면 도착
DRIVE_W = 0.5  # 직진 weight (약 9 units/초, 1단계 측정)
STEP_SEC = 0.55  # 명령 주기 (1단계 측정)
BODY_RATE = 40.0  # 차체 회전 속도 °/초 (1단계 측정)
PIVOT_ANGLE = 25.0  # 방향 오차가 이보다 크면 멈춰서 회전

# ---------- 저장 경로 ----------
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)


# ---------- 공유 상태 ----------
def fresh_route():
    return {"phase": "WAIT", "hide_point": None, "hide_start": None, "last_print": -999.0}


STATE = {
    "run_id": None,
    "action_log": None,
    "sim_t": None,  # /info에서 받은 시뮬레이션 시간 (Versus에서도 갱신됨)
    "self": None,  # /get_action에서 받은 우리 위치·차체 방향 {"x","z","body_x"}
    "obstacles": [],  # 최근 장애물 목록
    "route": fresh_route(),
}
LOCK = threading.Lock()


def append_csv(path, row: dict):
    """딕셔너리 한 줄을 CSV에 추가 (파일이 없으면 헤더부터 작성)"""
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


# ---------- 각도·이동 계산 (1단계에서 확인한 규칙) ----------
def yaw_to(src, dst):
    """0° = +z, 시계 방향 증가 → atan2(Δx, Δz)"""
    return math.degrees(math.atan2(dst[0] - src[0], dst[1] - src[1])) % 360


def angle_diff(target, current):
    return (target - current + 180) % 360 - 180


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def make_cmd(ws=("STOP", 1.0), ad=("", 0.0)):
    """포탑(QE, RF)은 항상 비워 둠 → turret.x = 차체 방향 유지"""
    return {
        "moveWS": {"command": ws[0], "weight": round(ws[1], 3)},
        "moveAD": {"command": ad[0], "weight": round(ad[1], 3)},
        "turretQE": {"command": "", "weight": 0.0},
        "turretRF": {"command": "", "weight": 0.0},
        "fire": False,
    }


def drive_to(pos, body_x, target):
    """target (x, z)로 가는 명령, 남은 거리, 방향 오차"""
    d = math.hypot(target[0] - pos[0], target[1] - pos[1])
    err = angle_diff(yaw_to(pos, target), body_x)
    turn = (
        ("D" if err > 0 else "A", clamp(abs(err) / (BODY_RATE * STEP_SEC), 0.05, 1.0))
        if abs(err) > 3
        else ("", 0.0)
    )
    ws = ("STOP", 1.0) if abs(err) > PIVOT_ANGLE else ("W", clamp(d / 20.0, 0.2, DRIVE_W))
    return make_cmd(ws, turn), d, err


def pick_hide_point(obstacles):
    """출발 위치에서 가장 가까운 집을 골라, 적 반대편 뒤쪽 지점을 숨는 곳으로 정함"""
    best = None
    for b in obstacles:
        cx, cz = (b["x_min"] + b["x_max"]) / 2, (b["z_min"] + b["z_max"]) / 2
        d = math.hypot(cx - START[0], cz - START[1])
        if best is None or d < best[0]:
            best = (d, cx, cz)
    _, cx, cz = best
    ux, uz = cx - ENEMY_EXPECTED[0], cz - ENEMY_EXPECTED[1]  # 적 → 집 방향
    n = math.hypot(ux, uz)
    return (cx + ux / n * HIDE_BEHIND, cz + uz / n * HIDE_BEHIND), (cx, cz)


app = Flask("stage3_player")


@app.route("/init", methods=["GET"])
def init():
    run_id = time.strftime("%Y%m%d_%H%M%S")
    with LOCK:
        STATE["run_id"] = run_id
        STATE["action_log"] = os.path.join(LOG_DIR, f"stage3_player_{run_id}.csv")
        STATE["sim_t"] = None
        STATE["self"] = None
        STATE["route"] = fresh_route()
    config = {
        "startMode": "start",
        "blStartX": START[0],
        "blStartY": 10,
        "blStartZ": START[1],
        "rdStartX": 150,
        "rdStartY": 10,
        "rdStartZ": 150,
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
    print(f"🛠️ /init 전송 (run {run_id})")
    return jsonify(config)


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    data = request.get_json(silent=True) or {}
    obs = data.get("obstacles", [])
    with LOCK:
        STATE["obstacles"] = obs
    path = os.path.join(LOG_DIR, f"obstacles_{time.strftime('%Y%m%d_%H%M%S')}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=1)
    print(f"🧱 장애물 {len(obs)}개 받음")
    for b in obs:
        print(
            f"   x {b['x_min']:.1f}~{b['x_max']:.1f}  z {b['z_min']:.1f}~{b['z_max']:.1f}  "
            f"(중심 {(b['x_min'] + b['x_max']) / 2:.1f}, {(b['z_min'] + b['z_max']) / 2:.1f})"
        )
    return jsonify({"status": "success"})


@app.route("/info", methods=["POST"])
def info():
    """Versus 모드에서는 시간만 믿을 수 있으므로 시간만 사용"""
    data = request.get_json(force=True) or {}
    with LOCK:
        STATE["sim_t"] = data.get("time")
    return jsonify({"status": "success", "control": ""})


@app.route("/state", methods=["GET"])
def state():
    """적 서버가 우리 위치·시간·장애물 목록을 가져가는 창구 (위치는 /get_action 값)"""
    with LOCK:
        me, sim_t, obs = STATE["self"], STATE["sim_t"], STATE["obstacles"]
    if me is None or sim_t is None:
        return jsonify({"ready": False})
    return jsonify(
        {"ready": True, "time": sim_t, "playerPos": {"x": me["x"], "z": me["z"]}, "obstacles": obs}
    )


@app.route("/get_action", methods=["POST"])
def get_action():
    req = request.get_json(force=True) or {}
    rpos = req.get("position") or {}
    rtur = req.get("turret") or {}
    if not rpos:
        return jsonify(make_cmd())
    pos = (rpos.get("x", START[0]), rpos.get("z", START[1]))  # 진짜 현재 위치
    body_x = rtur.get("x", 0.0) % 360  # 포탑을 안 돌리므로 = 차체 방향

    with LOCK:
        STATE["self"] = {"x": pos[0], "z": pos[1], "body_x": body_x}  # /state로 공개할 위치 갱신
        obs, r, sim_t = STATE["obstacles"], STATE["route"], STATE["sim_t"]
        if sim_t is None:
            return jsonify(make_cmd())

        cmd, d, err = make_cmd(), None, None
        if r["phase"] == "WAIT":
            if obs and sim_t >= START_T:
                r["hide_point"], center = pick_hide_point(obs)
                r["phase"] = "GO_HIDE"
                print(
                    f"🏃 [{sim_t:5.1f}s] 숨기 시작 → 집 중심 {center[0]:.1f},{center[1]:.1f} / "
                    f"숨는 지점 {r['hide_point'][0]:.1f},{r['hide_point'][1]:.1f}"
                )
        elif r["phase"] == "GO_HIDE":
            cmd, d, err = drive_to(pos, body_x, r["hide_point"])
            if d <= ARRIVE_DIST:
                cmd = make_cmd()
                r["phase"], r["hide_start"] = "HIDE", sim_t
                print(
                    f"🫥 [{sim_t:5.1f}s] 숨는 지점 도착 ({pos[0]:.1f},{pos[1]:.1f}) → {HIDE_SEC:.0f}초 정지"
                )
        elif r["phase"] == "HIDE":
            if sim_t - r["hide_start"] >= HIDE_SEC:
                r["phase"] = "GO_BACK"
                print(f"🚶 [{sim_t:5.1f}s] 원래 자리로 복귀 시작")
        elif r["phase"] == "GO_BACK":
            cmd, d, err = drive_to(pos, body_x, START)
            if d <= ARRIVE_DIST:
                cmd = make_cmd()
                r["phase"] = "DONE"
                print(f"🏁 [{sim_t:5.1f}s] 복귀 완료 ({pos[0]:.1f},{pos[1]:.1f})")

        # 이동 중 진행 상황 (3초마다)
        if r["phase"] in ("GO_HIDE", "GO_BACK") and sim_t - r["last_print"] >= 3.0:
            print(
                f"   [{sim_t:5.1f}s] {r['phase']} 위치 ({pos[0]:.1f},{pos[1]:.1f}) 차체 {body_x:.1f}° "
                f"방향오차 {err if err is None else round(err, 1)}  남은거리 {d if d is None else round(d, 1)}  "
                f"명령 {cmd['moveWS']['command']}/{cmd['moveAD']['command'] or '-'}"
            )
            r["last_print"] = sim_t
        path, phase = STATE["action_log"], r["phase"]

    if path:
        append_csv(
            path,
            {
                "wall": time.time(),
                "sim_time": sim_t,
                "phase": phase,
                "x": pos[0],
                "z": pos[1],
                "body_x": round(body_x, 2),
                "ws": cmd["moveWS"]["command"],
                "ad": cmd["moveAD"]["command"],
            },
        )
    return jsonify(cmd)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    data = request.get_json() or {}
    print(f"💥[아군 탄] X={data.get('x')} Z={data.get('z')} hit={data.get('hit')}")
    return jsonify({"status": "OK"})


# 이번 단계에 안 쓰는 endpoint (받기만)
@app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"result": "success"})


@app.route("/collision", methods=["POST"])
def collision():
    data = request.get_json(silent=True) or {}
    print(f"🚧 충돌: {data.get('objectName')}")
    return jsonify({"status": "success"})


@app.route("/set_destination", methods=["POST"])
def set_destination():
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(
        f"🚀 3단계 아군 서버 [3-3 v3] 실행 (포트 5000) | {START_T:.0f}초 후 숨기 시작, {HIDE_SEC:.0f}초 숨기"
    )
    app.run(host="0.0.0.0", port=5000, threaded=True)
