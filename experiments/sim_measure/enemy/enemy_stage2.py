# ============================================================
# enemy_stage2.py : 2단계 적 서버 (포트 5100)  [v5]
#  - 시뮬레이터 Versus 모드에서 사용 (Red Url = 5100)
#  - RUN_MODE = "attack"    : 이동 → 정밀 조준 → 사격 → 명중 집계
#    RUN_MODE = "calibrate" : 이동 → 포신 각도별 1발씩 사격 → 사거리 표 저장
#  - [v5] 정밀 조준: 허용 오차 축소, 최소 weight 0.02 실험, 1.5 멀리 겨냥,
#         8초 안에 못 맞추면 그 상태로 사격 (무한 조준 방지)
#  - 적 차체 방향은 포탑 각도로 추정: 차체 = turret.x - offset
#  - 명중 판정은 적 탄착의 hit 값 ("blue" = 우리 전차 명중)
# ============================================================
import csv
import itertools
import math
import os
import threading
import time

import requests
from flask import Flask, jsonify, request

# ---------- 실행 모드 ----------
RUN_MODE = "attack"  # "attack" 또는 "calibrate"
ELEV_LIST = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]  # calibrate 모드에서 잴 포신 각도들 (°)

# ---------- 사거리 표 (2단계 측정값, 실제 포신 각도 기준, 평지) ----------
GUN_TABLE_DATA = [
    (0.00, 42.53),
    (1.82, 54.83),
    (3.84, 71.50),
    (5.83, 90.23),
    (9.91, 129.09),
]
GUN_MIN, GUN_MAX = -5.0, 10.0  # 포신 한계 (1단계 측정값)

# ---------- 조준 정밀도 (v5) ----------
AIM_TOL_X = 0.3  # 좌우 허용 오차 (°)  ← 1.0에서 축소
AIM_TOL_Y = 0.1  # 포신 허용 오차 (°)  ← 0.3에서 축소
TURRET_MIN_W = 0.02  # 포탑 최소 weight (0.1보다 작은 값이 먹히는지 실험)
GUN_MIN_W = 0.02  # 포신 최소 weight
RANGE_BIAS = 1.5  # 전차 중심보다 이만큼 멀리 겨냥
AIM_TIMEOUT = 8.0  # 이 시간(초) 안에 허용 오차에 못 들어오면 그냥 사격

# ---------- 설정 ----------
PLAYER_STATE_URL = "http://127.0.0.1:5000/state"  # 아군 서버의 공유 창구
WAYPOINT = (110.0, 110.0)  # 적이 이동할 지점 (x, z)
ARRIVE_DIST = 5.0  # 이 거리 안이면 도착
RELOAD_SEC = 6.2  # 재장전 (측정값 6.0초 + 여유)
MAX_SHOTS = 5  # attack 모드 최대 사격 수

STEP_SEC = 0.55  # 명령 하나가 유지되는 시간 (측정값)
TURRET_RATE = 40.0  # 포탑 최대 회전 속도 °/초 (측정값)
BODY_RATE = 40.0  # 차체 최대 회전 속도 °/초 (측정값)
GUN_RATE_GUESS = 10.0  # 포신 위아래 속도 °/초 (추정값)
PIVOT_ANGLE = 25.0  # 방향 오차가 이보다 크면 멈춰서 제자리 회전
PRINT_EVERY = 5.0  # 이동 중 진행 상황 출력 간격 (초)

# ---------- 로그 ----------
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
RUN_ID = time.strftime("%Y%m%d_%H%M%S")
ENEMY_LOG = os.path.join(LOG_DIR, f"stage2_enemy_{RUN_ID}.csv")
BULLET_LOG = os.path.join(LOG_DIR, f"stage2_enemy_bullet_{RUN_ID}.csv")
GUN_TABLE = os.path.join(LOG_DIR, f"gun_table_{RUN_ID}.csv")
SHOT_LOG = os.path.join(LOG_DIR, f"stage2_shots_{RUN_ID}.csv")

LOCK = threading.Lock()


# ---------- 적 상태 ----------
def fresh_state():
    return {
        "mode": "WAIT",
        "shots": 0,
        "hits": 0,
        "last_fire": -999.0,
        "last_sim": None,
        "turret_offset": 0.0,  # 포탑을 차체 대비 돌린 양
        "body_frozen": None,  # 조준·측정 중 고정해 둔 차체 방향
        "last_print": -999.0,
        "aim_start": None,  # 이번 발 조준을 시작한 시각 (타임아웃용)
        "cal_idx": 0,
        "pending": [],  # 쏘고 아직 탄착이 안 온 포탄들
        "table": [],
        "summary_done": False,
    }


STATE = fresh_state()


def append_csv(path, row: dict):
    """딕셔너리 한 줄을 CSV에 추가 (파일이 없으면 헤더부터 작성)"""
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


# ---------- 각도 계산 (1단계에서 확인한 규칙) ----------
def yaw_to(src, dst):
    """src에서 dst를 바라보는 방향. 0° = +z, 시계 방향 증가 → atan2(Δx, Δz)"""
    return math.degrees(math.atan2(dst["x"] - src["x"], dst["z"] - src["z"])) % 360


def angle_diff(target, current):
    """target - current 를 -180~180 범위로 (양수면 D/E 방향으로 돌면 됨)"""
    return (target - current + 180) % 360 - 180


def dist2d(a, b):
    return math.hypot(a["x"] - b["x"], a["z"] - b["z"])


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def elev_for_range(d):
    """사거리 표를 직선으로 이어서 거리 d에 필요한 포신 각도 계산 (표 밖은 양 끝 기울기로 연장)"""
    pts = GUN_TABLE_DATA
    if d <= pts[0][1]:
        (e0, r0), (e1, r1) = pts[0], pts[1]
    elif d >= pts[-1][1]:
        (e0, r0), (e1, r1) = pts[-2], pts[-1]
    else:
        for (e0, r0), (e1, r1) in itertools.pairwise(pts):
            if r0 <= d <= r1:
                break
    elev = e0 + (d - r0) * (e1 - e0) / (r1 - r0)
    return clamp(elev, GUN_MIN, GUN_MAX)


def make_cmd(ws=("STOP", 1.0), ad=("", 0.0), qe=("", 0.0), rf=("", 0.0), fire=False):
    return {
        "moveWS": {"command": ws[0], "weight": round(ws[1], 3)},
        "moveAD": {"command": ad[0], "weight": round(ad[1], 3)},
        "turretQE": {"command": qe[0], "weight": round(qe[1], 3)},
        "turretRF": {"command": rf[0], "weight": round(rf[1], 3)},
        "fire": fire,
    }


def fetch_state():
    """아군 서버에서 최신 상태 가져오기 (실패하면 None)"""
    try:
        return requests.get(PLAYER_STATE_URL, timeout=0.3).json()
    except Exception:  # noqa: BLE001
        return None


def drive_cmd(my_pos, body_x, target_xz):
    """지정 지점으로 이동하는 명령 (포탑은 건드리지 않음)"""
    target = {"x": target_xz[0], "z": target_xz[1]}
    d = dist2d(my_pos, target)
    err = angle_diff(yaw_to(my_pos, target), body_x)
    if abs(err) > 3:
        turn = ("D" if err > 0 else "A", clamp(abs(err) / (BODY_RATE * STEP_SEC), 0.1, 1.0))
    else:
        turn = ("", 0.0)
    ws = ("STOP", 1.0) if abs(err) > PIVOT_ANGLE else ("W", clamp(d / 40.0, 0.2, 0.8))
    return ws, turn, d, err


def turret_cmd(my_pos, turret_x, turret_y, target_pos, gun_target):
    """target_pos 쪽으로 포탑을 돌리고 포신을 gun_target 각도로 맞추는 명령 (작은 weight 허용)"""
    ex = angle_diff(yaw_to(my_pos, target_pos), turret_x)  # 좌우 오차
    ey = gun_target - turret_y  # 위아래 오차 (+면 R로 올림)
    if abs(ex) > AIM_TOL_X:
        qe = ("E" if ex > 0 else "Q", clamp(abs(ex) / (TURRET_RATE * STEP_SEC), TURRET_MIN_W, 1.0))
    else:
        qe = ("", 0.0)
    if abs(ey) > AIM_TOL_Y:
        rf = ("R" if ey > 0 else "F", clamp(abs(ey) / (GUN_RATE_GUESS * STEP_SEC), GUN_MIN_W, 1.0))
    else:
        rf = ("", 0.0)
    return qe, rf, ex, ey


def set_mode(new_mode, why=""):
    if STATE["mode"] != new_mode:
        print(f"🔀 적 상태: {STATE['mode']} → {new_mode} {why}")
        STATE["mode"] = new_mode


def print_table():
    """calibrate 결과 표 출력"""
    print("\n📏 포신 각도별 사거리 표")
    print("  각도(°)   사거리    탄착 높이   결과")
    for r in sorted(STATE["table"], key=lambda r: r["elev"]):
        print(f"  {r['elev']:6.2f}   {r['range']:7.2f}   {r['impact_y']:7.2f}    {r['hit']}")
    print(f"💾 저장: {GUN_TABLE}\n")


app = Flask("enemy_stage2")


@app.route("/get_action", methods=["POST"])
def get_action():
    global STATE
    data = request.get_json(force=True) or {}
    my_pos = data.get("position", {})
    tur = data.get("turret", {})
    tx, ty = tur.get("x", 0.0), tur.get("y", 0.0)

    st = fetch_state()
    if not st or not st.get("ready"):
        return jsonify(make_cmd())  # 아직 우리 위치 정보 없음 → 대기

    player = st["playerPos"]
    sim_t = st.get("time") or 0.0

    with LOCK:
        # 시뮬레이터가 Restart 되면 (시간이 뒤로 감) 처음부터 다시
        if STATE["last_sim"] is not None and sim_t < STATE["last_sim"] - 1.0:
            STATE = fresh_state()
            print("🔄 Restart 감지 → 처음부터")
        STATE["last_sim"] = sim_t

        # ---- 차체 방향 추정 ----
        if STATE["mode"] in ("AIM", "CAL", "DONE"):
            body_x = STATE["body_frozen"]  # 차체 정지 → 고정값
            STATE["turret_offset"] = angle_diff(tx, body_x)  # 포탑을 돌린 만큼 offset 갱신
        else:
            body_x = (tx - STATE["turret_offset"]) % 360  # 이동 중엔 포탑 각도로 계산

        cmd = make_cmd()
        d_target, head_err, ex, ey, fire, gun_target = None, None, None, None, False, None
        dist_player = dist2d(my_pos, player)

        if STATE["mode"] == "WAIT":
            set_mode("MOVE", f"→ 목표 지점 {WAYPOINT}")

        # ---- 이동 ----
        if STATE["mode"] == "MOVE":
            ws, turn, d_target, head_err = drive_cmd(my_pos, body_x, WAYPOINT)
            if d_target <= ARRIVE_DIST:
                STATE["body_frozen"] = body_x
                next_mode = "CAL" if RUN_MODE == "calibrate" else "AIM"
                set_mode(next_mode, f"(도착, 남은 거리 {d_target:.1f}, 차체 {body_x:.1f}°)")
            else:
                cmd = make_cmd(ws=ws, ad=turn)  # 포탑 명령은 비워 둠 (중요)
                if sim_t - STATE["last_print"] >= PRINT_EVERY:
                    print(
                        f"🚚 이동 중 sim_t={sim_t:5.1f}  위치=({my_pos.get('x'):.1f}, {my_pos.get('z'):.1f})  "
                        f"차체={body_x:6.1f}°  방향오차={head_err:6.1f}°  남은거리={d_target:5.1f}  명령={ws[0]}/{turn[0]}"
                    )
                    STATE["last_print"] = sim_t

        # ---- 포신 각도별 사거리 측정 (calibrate) ----
        if STATE["mode"] == "CAL":
            idx = STATE["cal_idx"]
            if idx < len(ELEV_LIST):
                gun_target = ELEV_LIST[idx]
                qe, rf, ex, ey = turret_cmd(my_pos, tx, ty, player, gun_target)
                aimed = abs(ex) <= AIM_TOL_X and abs(ey) <= AIM_TOL_Y
                reloaded = (sim_t - STATE["last_fire"]) >= RELOAD_SEC
                if aimed and reloaded:
                    fire = True
                    STATE["pending"].append(
                        {
                            "elev": gun_target,
                            "turret_y": ty,
                            "dist": dist_player,
                            "fire_x": my_pos.get("x"),
                            "fire_y": my_pos.get("y"),
                            "fire_z": my_pos.get("z"),
                            "sim_t": sim_t,
                        }
                    )
                    STATE["last_fire"] = sim_t
                    STATE["cal_idx"] += 1
                    print(
                        f"🎯 측정 사격 {idx + 1}/{len(ELEV_LIST)}  목표 {gun_target:.1f}°  실제 포신 {ty:.2f}°"
                    )
                cmd = make_cmd(qe=qe, rf=rf, fire=fire)
            elif not STATE["pending"]:
                set_mode("DONE", "(사거리 측정 완료)")
                print_table()

        # ---- 공격 (attack): 정밀 조준 ----
        if STATE["mode"] == "AIM":
            gun_target = elev_for_range(dist_player + RANGE_BIAS)  # 중심보다 조금 멀리
            qe, rf, ex, ey = turret_cmd(my_pos, tx, ty, player, gun_target)
            reloaded = (sim_t - STATE["last_fire"]) >= RELOAD_SEC
            if reloaded and STATE["aim_start"] is None:
                STATE["aim_start"] = sim_t  # 재장전 끝난 시점부터 조준 시간 측정
            aimed = abs(ex) <= AIM_TOL_X and abs(ey) <= AIM_TOL_Y
            timeout = STATE["aim_start"] is not None and (sim_t - STATE["aim_start"]) >= AIM_TIMEOUT
            if STATE["shots"] < MAX_SHOTS:
                print(
                    f"🔧 조준 sim_t={sim_t:5.1f}  좌우 {ex:+6.2f}° ({qe[0] or '-'} {qe[1]:.2f})  "
                    f"포신 {ey:+6.2f}° ({rf[0] or '-'} {rf[1]:.2f})  포신 실제 {ty:.2f}°"
                )
            if reloaded and (aimed or timeout) and STATE["shots"] < MAX_SHOTS:
                fire = True
                qe, rf = ("", 0.0), ("", 0.0)  # 쏘는 순간엔 움직이지 않음
                STATE["shots"] += 1
                STATE["last_fire"] = sim_t
                STATE["aim_start"] = None
                STATE["pending"].append(
                    {
                        "elev": gun_target,
                        "turret_y": ty,
                        "dist": dist_player,
                        "aim_err_x": ex,
                        "aim_err_y": ey,
                        "timeout": timeout,
                        "fire_x": my_pos.get("x"),
                        "fire_y": my_pos.get("y"),
                        "fire_z": my_pos.get("z"),
                        "sim_t": sim_t,
                    }
                )
                why = "⏰ 시간 초과" if (timeout and not aimed) else "조준 완료"
                print(
                    f"🔥 적 사격 {STATE['shots']}/{MAX_SHOTS} ({why})  거리={dist_player:.1f}  "
                    f"포신 목표 {gun_target:.2f}° / 실제 {ty:.2f}°  좌우 오차 {ex:+.2f}°"
                )
            cmd = make_cmd(qe=qe, rf=rf, fire=fire)
            if STATE["shots"] >= MAX_SHOTS and not STATE["pending"]:
                set_mode("DONE", "(사격 완료)")

        if STATE["mode"] == "DONE":
            cmd = make_cmd()
            if RUN_MODE == "attack" and not STATE["summary_done"]:
                print(
                    f"\n🏁 결과: {STATE['shots']}발 중 {STATE['hits']}발 명중  | 기록 {SHOT_LOG}\n"
                )
                STATE["summary_done"] = True

        mode_now, offset_now = STATE["mode"], STATE["turret_offset"]

    # 기록
    append_csv(
        ENEMY_LOG,
        {
            "wall": time.time(),
            "sim_time": sim_t,
            "mode": mode_now,
            "enemy_x": my_pos.get("x"),
            "enemy_y": my_pos.get("y"),
            "enemy_z": my_pos.get("z"),
            "turret_x": tx,
            "turret_y": ty,
            "body_est": round(body_x, 2) if body_x is not None else None,
            "turret_offset": round(offset_now, 2),
            "player_x": player.get("x"),
            "player_z": player.get("z"),
            "dist_to_player": round(dist_player, 2),
            "dist_to_waypoint": d_target,
            "heading_err": head_err,
            "gun_target": gun_target,
            "aim_err_x": ex,
            "aim_err_y": ey,
            "ws": cmd["moveWS"]["command"],
            "ws_w": cmd["moveWS"]["weight"],
            "ad": cmd["moveAD"]["command"],
            "ad_w": cmd["moveAD"]["weight"],
            "qe": cmd["turretQE"]["command"],
            "qe_w": cmd["turretQE"]["weight"],
            "rf": cmd["turretRF"]["command"],
            "rf_w": cmd["turretRF"]["weight"],
            "fire": fire,
        },
    )
    return jsonify(cmd)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    """적이 쏜 포탄의 탄착. 쏜 기록과 짝지어 사거리·명중 여부 기록"""
    data = request.get_json() or {}
    impact = {"x": data.get("x", 0.0), "z": data.get("z", 0.0)}
    hit = data.get("hit")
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
    with LOCK:
        shot = STATE["pending"].pop(0) if STATE["pending"] else None
        if hit == "blue":
            STATE["hits"] += 1
    if not shot:
        print(f"💥[적 탄] X={data.get('x')} Z={data.get('z')} hit={hit}")
        return jsonify({"status": "OK"})

    rng = dist2d({"x": shot["fire_x"], "z": shot["fire_z"]}, impact)
    row = {
        "elev": shot["elev"],
        "turret_y": shot["turret_y"],
        "dist_to_player": round(shot["dist"], 2),
        "aim_err_x": shot.get("aim_err_x"),
        "aim_err_y": shot.get("aim_err_y"),
        "timeout": shot.get("timeout"),
        "fire_x": shot["fire_x"],
        "fire_y": shot["fire_y"],
        "fire_z": shot["fire_z"],
        "impact_x": data.get("x"),
        "impact_y": data.get("y"),
        "impact_z": data.get("z"),
        "range": round(rng, 3),
        "hit": hit,
        "sim_t": shot["sim_t"],
    }
    if RUN_MODE == "calibrate":
        with LOCK:
            STATE["table"].append(row)
        append_csv(GUN_TABLE, row)
        print(f"💥[적 탄] 포신 {shot['elev']:.1f}° → 사거리 {rng:.2f}  hit={hit}")
    else:
        append_csv(SHOT_LOG, row)
        mark = "🎯 명중!" if hit == "blue" else "❌ 빗나감"
        print(
            f"💥[적 탄] {mark}  포신 {shot['turret_y']:.2f}°  거리 {shot['dist']:.1f}  "
            f"탄착 사거리 {rng:.1f}  hit={hit}"
        )
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(f"🚀 2단계 적 서버 [v5] 실행 (포트 5100) | 모드 {RUN_MODE} | 목표 지점 {WAYPOINT}")
    print(
        f"   거리 94.4(+{RANGE_BIAS}) → 포신 {elev_for_range(94.4 + RANGE_BIAS):.2f}°  |  "
        f"허용 오차 좌우 {AIM_TOL_X}° / 포신 {AIM_TOL_Y}°  |  최소 weight {TURRET_MIN_W}"
    )
    app.run(host="0.0.0.0", port=5100, threaded=True)
