# ============================================================
# enemy_stage3.py : 3단계 적 서버 (포트 5100)  [3-3 동적 테스트]
#  - 시뮬레이터 Versus 모드에서 사용 (Red Url = 5100)
#  - 순서: MOVE(지정 지점으로 이동) → WATCH(제자리 감시)
#  - WATCH: 매 순간 가시선 계산 (geometry\los.py)
#      보임  → 마지막으로 본 위치 갱신, 조준, 사격
#      안 보임 → 사격 중지, 마지막으로 본 위치를 계속 겨눔
#  - 적은 아군 서버 /state에서 우리 위치를 받지만, "보일 때만" 아는 것으로 처리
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

from los import line_of_sight  # 3-2에서 검증한 가시선 함수

# ---------- 사거리 표 (2단계 측정값) ----------
GUN_TABLE_DATA = [(0.00, 42.53), (1.82, 54.83), (3.84, 71.50), (5.83, 90.23), (9.91, 129.09)]
GUN_MIN, GUN_MAX = -5.0, 10.0

# ---------- 설정 ----------
PLAYER_STATE_URL = "http://127.0.0.1:5000/state"
WAYPOINT = (110.0, 110.0)  # 적이 멈출 지점 (아군 서버 ENEMY_EXPECTED와 같게)
ARRIVE_DIST = 5.0
AIM_TOL_X = 0.5  # 움직이는 표적이라 2단계(0.3°)보다 조금 넓게
AIM_TOL_Y = 0.15
RANGE_BIAS = 1.5  # 전차 중심보다 조금 멀리 겨냥
AIM_TIMEOUT = 4.0  # 보이는 상태에서 이 시간 안에 못 맞추면 그냥 사격
RELOAD_SEC = 6.2
TURRET_MIN_W, GUN_MIN_W = 0.02, 0.02
STEP_SEC = 0.55
TURRET_RATE = 40.0
BODY_RATE = 40.0
GUN_RATE = 5.3  # 2단계 측정값 (weight 1.0 기준 °/초)
PIVOT_ANGLE = 25.0

# ---------- 로그 ----------
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
RUN_ID = time.strftime("%Y%m%d_%H%M%S")
ENEMY_LOG = os.path.join(LOG_DIR, f"stage3_enemy_{RUN_ID}.csv")
BULLET_LOG = os.path.join(LOG_DIR, f"stage3_enemy_bullet_{RUN_ID}.csv")
LOCK = threading.Lock()


def fresh_state():
    return {
        "mode": "WAIT",
        "last_sim": None,
        "turret_offset": 0.0,
        "body_frozen": None,
        "visible": None,  # 직전 가시 상태 (True/False/None)
        "changed_at": None,  # 가시 상태가 바뀐 시각
        "last_seen": None,  # 마지막으로 본 우리 위치 {"x","z"}
        "last_seen_t": None,
        "aim_start": None,
        "last_fire": -999.0,
        "shots": 0,
        "hits": 0,
        "pending": 0,
        "vis_time": 0.0,
        "hid_time": 0.0,
        "prev_t": None,
        "lost_count": 0,
    }


STATE = fresh_state()


def append_csv(path, row: dict):
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


def yaw_to(src, dst):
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


def drive_cmd(my_pos, body_x, target_xz):
    target = {"x": target_xz[0], "z": target_xz[1]}
    d = dist2d(my_pos, target)
    err = angle_diff(yaw_to(my_pos, target), body_x)
    turn = (
        ("D" if err > 0 else "A", clamp(abs(err) / (BODY_RATE * STEP_SEC), 0.1, 1.0))
        if abs(err) > 3
        else ("", 0.0)
    )
    ws = ("STOP", 1.0) if abs(err) > PIVOT_ANGLE else ("W", clamp(d / 40.0, 0.2, 0.8))
    return ws, turn, d


def turret_cmd(my_pos, tx, ty, target, gun_target):
    ex = angle_diff(yaw_to(my_pos, target), tx)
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


app = Flask("enemy_stage3")


@app.route("/get_action", methods=["POST"])
def get_action():
    global STATE
    data = request.get_json(force=True) or {}
    my_pos = data.get("position", {})
    tur = data.get("turret", {})
    tx, ty = tur.get("x", 0.0), tur.get("y", 0.0)

    st = fetch_state()
    if not st or not st.get("ready"):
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

        # 차체 방향 추정 (이동 중엔 포탑 고정, 감시 중엔 차체 정지)
        if S["mode"] == "WATCH":
            body_x = S["body_frozen"]
            S["turret_offset"] = angle_diff(tx, body_x)
        else:
            body_x = (tx - S["turret_offset"]) % 360

        cmd = make_cmd()
        visible, blk, blk_d, fire, gun_target, ex, ey = None, None, None, False, None, None, None

        if S["mode"] == "WAIT":
            S["mode"] = "MOVE"
            print(f"🔀 MOVE → 목표 지점 {WAYPOINT}")

        if S["mode"] == "MOVE":
            ws, turn, d = drive_cmd(my_pos, body_x, WAYPOINT)
            if d <= ARRIVE_DIST:
                S["body_frozen"] = body_x
                S["mode"] = "WATCH"
                print(f"🔀 WATCH (도착, 차체 {body_x:.1f}°) → 감시 시작")
            else:
                cmd = make_cmd(ws=ws, ad=turn)

        if S["mode"] == "WATCH":
            # ---- 가시선 판단 ----
            visible, blk, blk_d = line_of_sight(my_pos, player, obstacles)

            # 보임/안 보임 시간 누적
            if S["prev_t"] is not None and S["visible"] is not None:
                dt = sim_t - S["prev_t"]
                S["vis_time" if S["visible"] else "hid_time"] += dt
            S["prev_t"] = sim_t

            # 상태가 바뀌는 순간 출력
            if visible != S["visible"]:
                held = (
                    f"{sim_t - S['changed_at']:.1f}초 유지 후"
                    if S["changed_at"] is not None
                    else "처음"
                )
                if visible:
                    print(
                        f"👁️  [{sim_t:5.1f}s] 보임   ({held})  거리 {dist2d(my_pos, player):.1f}  "
                        f"우리 위치 ({player['x']:.1f},{player['z']:.1f})"
                    )
                else:
                    S["lost_count"] += 1
                    ls = S["last_seen"]
                    ls_txt = (
                        f"마지막으로 본 위치 ({ls['x']:.1f},{ls['z']:.1f})" if ls else "본 적 없음"
                    )
                    print(
                        f"🙈 [{sim_t:5.1f}s] 놓침   ({held})  가린 장애물 #{blk} (거리 {blk_d:.1f})  {ls_txt}"
                    )
                S["visible"], S["changed_at"] = visible, sim_t

            if visible:
                # 보임 → 기억 갱신, 조준, 사격
                S["last_seen"], S["last_seen_t"] = {"x": player["x"], "z": player["z"]}, sim_t
                target = player
                gun_target = elev_for_range(dist2d(my_pos, player) + RANGE_BIAS)
                qe, rf, ex, ey = turret_cmd(my_pos, tx, ty, target, gun_target)
                reloaded = (sim_t - S["last_fire"]) >= RELOAD_SEC
                if reloaded and S["aim_start"] is None:
                    S["aim_start"] = sim_t
                aimed = abs(ex) <= AIM_TOL_X and abs(ey) <= AIM_TOL_Y
                timeout = S["aim_start"] is not None and (sim_t - S["aim_start"]) >= AIM_TIMEOUT
                if reloaded and (aimed or timeout):
                    fire, qe, rf = True, ("", 0.0), ("", 0.0)
                    S["shots"] += 1
                    S["pending"] += 1
                    S["last_fire"], S["aim_start"] = sim_t, None
                    print(
                        f"🔥 [{sim_t:5.1f}s] 사격 #{S['shots']}  거리 {dist2d(my_pos, player):.1f}  "
                        f"좌우 오차 {ex:+.2f}°  {'(시간 초과)' if timeout and not aimed else ''}"
                    )
                cmd = make_cmd(qe=qe, rf=rf, fire=fire)
            else:
                # 안 보임 → 사격 안 함, 마지막으로 본 곳을 계속 겨눔
                S["aim_start"] = None
                if S["last_seen"]:
                    gun_target = elev_for_range(dist2d(my_pos, S["last_seen"]) + RANGE_BIAS)
                    qe, rf, ex, ey = turret_cmd(my_pos, tx, ty, S["last_seen"], gun_target)
                    cmd = make_cmd(qe=qe, rf=rf)

        mode_now = S["mode"]
        stats = (S["vis_time"], S["hid_time"], S["lost_count"], S["shots"], S["hits"])

    append_csv(
        ENEMY_LOG,
        {
            "wall": time.time(),
            "sim_time": sim_t,
            "mode": mode_now,
            "enemy_x": my_pos.get("x"),
            "enemy_z": my_pos.get("z"),
            "turret_x": tx,
            "turret_y": ty,
            "player_x": player.get("x"),
            "player_z": player.get("z"),
            "n_obstacles": len(obstacles),
            "visible": visible,
            "block_idx": blk,
            "block_dist": blk_d,
            "aim_err_x": ex,
            "aim_err_y": ey,
            "fire": fire,
            "vis_time": round(stats[0], 2),
            "hid_time": round(stats[1], 2),
            "lost_count": stats[2],
            "shots": stats[3],
            "hits": stats[4],
        },
    )
    return jsonify(cmd)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    data = request.get_json() or {}
    hit = data.get("hit")
    with LOCK:
        STATE["pending"] = max(0, STATE["pending"] - 1)
        if hit == "blue":
            STATE["hits"] += 1
        stats = (
            STATE["shots"],
            STATE["hits"],
            STATE["vis_time"],
            STATE["hid_time"],
            STATE["lost_count"],
        )
    append_csv(
        BULLET_LOG,
        {
            "wall": time.time(),
            "x": data.get("x"),
            "y": data.get("y"),
            "z": data.get("z"),
            "hit": hit,
        },
    )
    mark = "🎯 명중" if hit == "blue" else f"❌ {hit}"
    print(
        f"💥 적 탄착 {mark}  | 누적 {stats[1]}/{stats[0]}발  보인 시간 {stats[2]:.1f}초 / "
        f"가려진 시간 {stats[3]:.1f}초 / 놓친 횟수 {stats[4]}"
    )
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(
        f"🚀 3단계 적 서버 [3-3] 실행 (포트 5100) | 감시 지점 {WAYPOINT} | 로그 {os.path.basename(ENEMY_LOG)}"
    )
    app.run(host="0.0.0.0", port=5100, threaded=True)
