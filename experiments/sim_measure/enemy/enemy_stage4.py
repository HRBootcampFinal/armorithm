# ============================================================
# enemy_stage4.py : 4단계 적 서버 (포트 5100)  [최소 버전: 마지막 위치 추격]
#  - 시뮬레이터 Versus 모드에서 사용 (Red Url = 5100)
#  - 확인할 것: ① 숨으면 사격을 멈추는가  ② 마지막으로 본 위치로 따라오는가
#  - FSM: START → (보임) ENGAGE → (놓침) CHASE → (도착) HOLD
#         어느 상태든 다시 보이면 ENGAGE
#  - 차체 방향: 이동 중엔 포탑 고정 → 차체 = turret.x - offset
#               정지 중엔 차체 고정 → offset = turret.x - 차체
#               포탑을 돌린 직후에는 한 번 멈춰서 offset을 다시 잰 뒤 출발
# ============================================================
import csv
import math
import os
import sys
import threading
import time

import requests
from flask import Flask, jsonify, request

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
sys.path.append(os.path.join(BASE_DIR, "geometry"))
import itertools

from los import line_of_sight, point_in_box  # 3단계에서 검증한 가시선 함수

# ---------- 사거리 표 (2단계 측정값) ----------
GUN_TABLE_DATA = [(0.00, 42.53), (1.82, 54.83), (3.84, 71.50), (5.83, 90.23), (9.91, 129.09)]
GUN_MIN, GUN_MAX = -5.0, 10.0

# ---------- 설정 ----------
PLAYER_STATE_URL = "http://127.0.0.1:5000/state"
WAYPOINT = (110.0, 110.0)  # 처음 이동할 지점
ARRIVE_START = 5.0  # 처음 지점 도착 판정
ARRIVE_CHASE = 4.0  # 마지막 위치 도착 판정
LOS_MARGIN = 1.5  # 가시선 여유 (3단계: 집 충돌 범위가 네모보다 넓음)
CLEARANCE = 5.0  # 이동할 때 집과 유지할 간격
AIM_TOL_X, AIM_TOL_Y = 0.5, 0.15
RANGE_BIAS = 1.5
AIM_TIMEOUT = 4.0
RELOAD_SEC = 6.2
REACTION_SEC = 1.0  # 다시 보고 나서 이 시간 뒤부터 사격
TURRET_MIN_W, GUN_MIN_W = 0.02, 0.02
STEP_SEC = 0.55
TURRET_RATE, BODY_RATE, GUN_RATE = 40.0, 40.0, 5.3
PIVOT_ANGLE = 25.0
DRIVE_MAX_W = 0.8

# ---------- 로그 ----------
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
RUN_ID = time.strftime("%Y%m%d_%H%M%S")
TICK_LOG = os.path.join(LOG_DIR, f"stage4_enemy_{RUN_ID}.csv")
EVENT_LOG = os.path.join(LOG_DIR, f"stage4_events_{RUN_ID}.csv")
LOCK = threading.Lock()


def fresh_state():
    return {
        "mode": "START",
        "last_sim": None,
        "body": None,
        "offset": 0.0,
        "driving": True,
        "turret_moved_last": False,
        "last_seen": None,
        "lost_t": None,
        "react_until": 0.0,
        "aim_start": None,
        "last_fire": -999.0,
        "shots": 0,
        "hits": 0,
        "house_hits": 0,
    }


STATE = fresh_state()


# ---------- 기본 계산 ----------
def P(x, z):
    return {"x": x, "z": z}


def fmt(p):
    return f"({p['x']:.1f},{p['z']:.1f})" if p else "-"


def yaw_to(src, dst):
    """0° = +z, 시계 방향 증가 → atan2(Δx, Δz)"""
    return math.degrees(math.atan2(dst["x"] - src["x"], dst["z"] - src["z"])) % 360


def angle_diff(target, current):
    return (target - current + 180) % 360 - 180


def dist2d(a, b):
    return math.hypot(a["x"] - b["x"], a["z"] - b["z"])


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def elev_for_range(d):
    """사거리 표를 직선으로 이어서 거리 d에 필요한 포신 각도"""
    pts = GUN_TABLE_DATA
    if d <= pts[0][1]:
        (e0, r0), (e1, r1) = pts[0], pts[1]
    elif d >= pts[-1][1]:
        (e0, r0), (e1, r1) = pts[-2], pts[-1]
    else:
        for (e0, r0), (e1, r1) in itertools.pairwise(pts):
            if r0 <= d <= r1:
                break
    return clamp(e0 + (d - r0) * (e1 - e0) / (r1 - r0), GUN_MIN, GUN_MAX)


def make_cmd(ws=("STOP", 1.0), ad=("", 0.0), qe=("", 0.0), rf=("", 0.0), fire=False):
    return {
        "moveWS": {"command": ws[0], "weight": round(ws[1], 3)},
        "moveAD": {"command": ad[0], "weight": round(ad[1], 3)},
        "turretQE": {"command": qe[0], "weight": round(qe[1], 3)},
        "turretRF": {"command": rf[0], "weight": round(rf[1], 3)},
        "fire": fire,
    }


def fetch_state():
    try:
        return requests.get(PLAYER_STATE_URL, timeout=0.3).json()
    except Exception:  # noqa: BLE001
        return None


# ---------- 이동 (집을 피해서) ----------
def next_waypoint(pos, goal, obstacles):
    """goal까지 직선이 집에 막히면, 막는 집의 모서리 중 가장 짧은 우회점을 반환"""
    vis, idx, _ = line_of_sight(pos, goal, obstacles, margin=CLEARANCE)
    if vis:
        return goal
    b, m = obstacles[idx], CLEARANCE + 1.0
    corners = [
        P(b["x_min"] - m, b["z_min"] - m),
        P(b["x_min"] - m, b["z_max"] + m),
        P(b["x_max"] + m, b["z_min"] - m),
        P(b["x_max"] + m, b["z_max"] + m),
    ]
    best, best_cost = None, None
    for c in corners:
        if any(point_in_box(c, o, CLEARANCE) for o in obstacles):
            continue
        if not line_of_sight(pos, c, obstacles, margin=CLEARANCE)[0]:
            continue
        cost = dist2d(pos, c) + dist2d(c, goal)
        if best is None or cost < best_cost:
            best, best_cost = c, cost
    return best or goal


def drive_cmd(pos, body_x, target):
    """target으로 가는 명령 (포탑 명령은 비워 둠)"""
    d = dist2d(pos, target)
    err = angle_diff(yaw_to(pos, target), body_x)
    turn = (
        ("D" if err > 0 else "A", clamp(abs(err) / (BODY_RATE * STEP_SEC), 0.1, 1.0))
        if abs(err) > 3
        else ("", 0.0)
    )
    ws = ("STOP", 1.0) if abs(err) > PIVOT_ANGLE else ("W", clamp(d / 25.0, 0.25, DRIVE_MAX_W))
    return make_cmd(ws=ws, ad=turn)


def turret_cmd(pos, tx, ty, target, gun_target):
    ex = angle_diff(yaw_to(pos, target), tx)
    ey = gun_target - ty
    qe = (
        ("E" if ex > 0 else "Q", clamp(abs(ex) / (TURRET_RATE * STEP_SEC), TURRET_MIN_W, 1.0))
        if abs(ex) > AIM_TOL_X
        else ("", 0.0)
    )
    rf = (
        ("R" if ey > 0 else "F", clamp(abs(ey) / (GUN_RATE * STEP_SEC), GUN_MIN_W, 1.0))
        if abs(ey) > AIM_TOL_Y
        else ("", 0.0)
    )
    return qe, rf, ex, ey


# ---------- 로그 ----------
def append_csv(path, row: dict):
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


def log_event(sim_t, event, pos, player, last_seen, note=""):
    append_csv(
        EVENT_LOG,
        {
            "sim_time": round(sim_t, 2),
            "event": event,
            "enemy_x": pos.get("x"),
            "enemy_z": pos.get("z"),
            "player_x": player.get("x"),
            "player_z": player.get("z"),
            "last_seen_x": last_seen["x"] if last_seen else None,
            "last_seen_z": last_seen["z"] if last_seen else None,
            "note": note,
        },
    )


app = Flask("enemy_stage4")


@app.route("/get_action", methods=["POST"])
def get_action():
    global STATE
    data = request.get_json(force=True) or {}
    pos = data.get("position", {})
    tur = data.get("turret", {})
    tx, ty = tur.get("x", 0.0), tur.get("y", 0.0)

    st = fetch_state()
    if not st or not st.get("ready") or not pos:
        return jsonify(make_cmd())
    player = st["playerPos"]
    obstacles = st.get("obstacles", [])
    sim_t = st.get("time") or 0.0

    with LOCK:
        S = STATE
        if S["last_sim"] is not None and sim_t < S["last_sim"] - 1.0:
            STATE = S = fresh_state()
            print("🔄 Restart 감지 → 처음부터")
        S["last_sim"] = sim_t

        # ---- 차체 방향 추정 ----
        if S["driving"]:
            body = (tx - S["offset"]) % 360  # 이동 중: 포탑 고정이므로 포탑으로 계산
        else:
            body = S["body"] if S["body"] is not None else tx
            S["offset"] = angle_diff(tx, body)  # 정지 중: 포탑을 돌린 만큼 offset 갱신
        S["body"] = body

        # ---- 가시선 ----
        visible, blk, _ = line_of_sight(pos, player, obstacles, margin=LOS_MARGIN)
        cmd, drive, fire = make_cmd(), False, False

        if visible:
            S["last_seen"] = P(player["x"], player["z"])
            if S["mode"] != "ENGAGE":
                if S["lost_t"] is None:
                    print(
                        f"👁️  [{sim_t:5.1f}s] 처음 발견  거리 {dist2d(pos, player):.1f}  우리 {fmt(player)}"
                    )
                    log_event(sim_t, "FIRST_SEEN", pos, player, S["last_seen"])
                else:
                    gap = sim_t - S["lost_t"]
                    print(
                        f"👁️  [{sim_t:5.1f}s] 다시 발견  (놓친 지 {gap:.1f}초, {S['mode']} 중)  "
                        f"적 위치 {fmt(pos)}  우리 {fmt(player)}  거리 {dist2d(pos, player):.1f}"
                    )
                    log_event(
                        sim_t,
                        "REACQUIRED",
                        pos,
                        player,
                        S["last_seen"],
                        note=f"gap={gap:.2f};from={S['mode']}",
                    )
                S["mode"], S["react_until"], S["aim_start"] = "ENGAGE", sim_t + REACTION_SEC, None

            # ENGAGE: 멈춰서 조준·사격
            gun_target = elev_for_range(dist2d(pos, player) + RANGE_BIAS)
            qe, rf, ex, ey = turret_cmd(pos, tx, ty, player, gun_target)
            reloaded = (sim_t - S["last_fire"]) >= RELOAD_SEC
            if reloaded and S["aim_start"] is None:
                S["aim_start"] = sim_t
            aimed = abs(ex) <= AIM_TOL_X and abs(ey) <= AIM_TOL_Y
            timeout = S["aim_start"] is not None and (sim_t - S["aim_start"]) >= AIM_TIMEOUT
            if reloaded and sim_t >= S["react_until"] and (aimed or timeout):
                fire, qe, rf = True, ("", 0.0), ("", 0.0)
                S["shots"] += 1
                S["last_fire"], S["aim_start"] = sim_t, None
                print(
                    f"🔥 [{sim_t:5.1f}s] 사격 #{S['shots']}  거리 {dist2d(pos, player):.1f}  조준 오차 {ex:+.2f}°"
                )
                log_event(sim_t, "SHOT", pos, player, S["last_seen"])
            cmd = make_cmd(qe=qe, rf=rf, fire=fire)

        else:
            # ---- 안 보일 때: 사격 안 함 ----
            if S["mode"] == "ENGAGE":
                S["lost_t"] = sim_t
                S["mode"] = "CHASE"
                print(
                    f"🙈 [{sim_t:5.1f}s] 놓침 → 사격 중지, 마지막 위치 {fmt(S['last_seen'])}로 추격 "
                    f"(거리 {dist2d(pos, S['last_seen']):.1f})"
                )
                log_event(sim_t, "LOST", pos, player, S["last_seen"], note=f"blocker={blk}")

            if S["mode"] in ("START", "CHASE"):
                goal = P(*WAYPOINT) if S["mode"] == "START" else S["last_seen"]
                arrive = ARRIVE_START if S["mode"] == "START" else ARRIVE_CHASE
                if dist2d(pos, goal) <= arrive:
                    print(f"🛑 [{sim_t:5.1f}s] {S['mode']} 목표 {fmt(goal)} 도착, 안 보임 → 대기")
                    log_event(sim_t, "ARRIVED", pos, player, S["last_seen"], note=S["mode"])
                    S["mode"] = "HOLD"
                elif S["turret_moved_last"]:
                    pass  # 포탑 돌린 직후 → 한 번 멈춰서 offset 재측정
                else:
                    wp = next_waypoint(pos, goal, obstacles)
                    cmd, drive = drive_cmd(pos, body, wp), True

        S["driving"] = drive
        S["turret_moved_last"] = cmd["turretQE"]["command"] != ""
        mode_now = S["mode"]
        last_seen = S["last_seen"]

    append_csv(
        TICK_LOG,
        {
            "wall": time.time(),
            "sim_time": sim_t,
            "mode": mode_now,
            "visible": visible,
            "enemy_x": pos.get("x"),
            "enemy_z": pos.get("z"),
            "body_est": round(body, 2),
            "turret_x": tx,
            "player_x": player.get("x"),
            "player_z": player.get("z"),
            "last_seen_x": last_seen["x"] if last_seen else None,
            "last_seen_z": last_seen["z"] if last_seen else None,
            "ws": cmd["moveWS"]["command"],
            "ad": cmd["moveAD"]["command"],
            "qe": cmd["turretQE"]["command"],
            "fire": fire,
        },
    )
    return jsonify(cmd)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    data = request.get_json() or {}
    hit = data.get("hit")
    with LOCK:
        if hit == "blue":
            STATE["hits"] += 1
        elif str(hit).startswith("House"):
            STATE["house_hits"] += 1
        s = (STATE["shots"], STATE["hits"], STATE["house_hits"])
    mark = "🎯 명중" if hit == "blue" else f"❌ {hit}"
    print(f"💥 적 탄착 {mark}  | 사격 {s[0]}발 / 명중 {s[1]} / 집에 맞음 {s[2]}")
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(
        f"🚀 4단계 적 서버 [마지막 위치 추격] 실행 (포트 5100) | 로그 {os.path.basename(EVENT_LOG)}"
    )
    app.run(host="0.0.0.0", port=5100, threaded=True)
