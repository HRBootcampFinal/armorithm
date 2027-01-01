"""탄도 상수 식별 실험 서버 (포트 5000, Simulation 모드).

한 발씩 쏜다: 포신을 목표 각도로 돌림 -> 멈춰 안정 -> 발사 -> 탄착 보고(또는 타임아웃) -> 다음 발.
명령·발사·탄착은 shot_id로 묶어 data/shots.csv에 적는다. /info 원본은 data/info_<run>.csv,
처음 받은 /info·/update_bullet JSON은 data/raw_<run>.jsonl에 그대로 남긴다(S0 확인용).

실행 (저장소 루트):
  exp -m experiments.ballistics.run_experiment E1 --el=-4,-2,0,2,5,8,10 --az 45
  exp -m experiments.ballistics.run_experiment E0 --el 5 --n 10
  exp -m experiments.ballistics.run_experiment E3 --el 5 --rel 0 --drive W --w 1.0
그다음 시뮬레이터에서 Simulation 모드로 시작(Restart)한다.
"""

import argparse
import csv
import json
import logging
import math
import threading
import time
from pathlib import Path

from flask import Flask, jsonify, request

from experiments.ballistics.ballistics import aim_at, reported_elevation

DATA = Path(__file__).parent / "data"
DATA.mkdir(exist_ok=True)

YAW_RATE = 40.0  # °/s at weight 1 (셀37 실측)
PITCH_UP, PITCH_DOWN = 5.0, 5.0  # °/s at weight 1 (aim_resolution 실측, 2026-12-30)
YAW_TOL, PITCH_TOL = 1.0, 0.2  # 이 안이면 더 안 돌림 (°). 방위는 실제값을 기록하므로 느슨하게
STABLE_TICKS = 3  # 명령 없음 + 포신 변화 < STILL 이 연속 몇 틱
STILL = 0.005
SPEED_TOL = 0.05  # 정지 판정 (playerSpeed)
TIMEOUT = 12.0  # 탄착 대기 (s)
QUARANTINE = 10.0  # 타임아웃 뒤 늦은 보고 대기 (s)
RELOAD = 6.0  # 발사 후 다음 발까지 최소 (s). E0: 탄착 0.5초 뒤(발사 1.9초 뒤) 쏜 발은 나가지 않음

SHOT_COLS = [
    "shot_id", "exp", "run", "cmd_time", "fire_time", "impact_time", "tick_dt",
    "cmd_wall", "impact_wall", "own_x", "own_y", "own_z", "own_vx", "own_vy", "own_vz",
    "own_speed", "hull_pitch", "hull_roll", "hull_yaw", "cmd_azimuth", "cmd_elevation",
    "actual_azimuth", "actual_elevation", "impact_x", "impact_y", "impact_z",
    "impact_object", "note",
]  # fmt: skip


def parse():
    p = argparse.ArgumentParser()
    p.add_argument("exp")
    p.add_argument("--el", default="5", help="고각 목록 (쉼표)")
    p.add_argument("--az", default="45", help="월드 방위 목록 (쉼표, 0=+z, 시계방향)")
    p.add_argument("--rel", default=None, help="E3: 차체 기준 방위 목록 (쉼표, 0=정면)")
    p.add_argument("--n", type=int, default=1, help="조건당 발수")
    p.add_argument("--start", default="20,20", help="아군 시작 x,z")
    p.add_argument("--ws", default="0", help="E3: 주행 weight 목록 (쉼표, 0 = 정지 사격)")
    p.add_argument("--accel", type=float, default=9.0, help="E3: 주행 시작 후 사격까지 최소 (s)")
    p.add_argument(
        "--spots", default=None, help="E4/E5: 사격 자리 목록 'x,z;x,z' (가서 멈춘 뒤 정지 사격)"
    )
    p.add_argument(
        "--el-frame",
        default="world",
        choices=["world", "hull"],
        help="hull: --el을 차체 기준 고각으로 (고각 한계 안에서 쏨)",
    )
    p.add_argument(
        "--inward",
        action="store_true",
        help="--az를 사격 자리에서 맵 중앙(150,150) 방위에 더하는 오프셋으로 (맵 밖으로 안 나가게)",
    )
    p.add_argument(
        "--aimpts",
        default=None,
        help="히트박스: 적 기준 겨냥점 'lat,h;..' (lat = 시선에 수직 오른쪽 m, h = 적 위치 위 m)",
    )
    p.add_argument(
        "--from", dest="start_i", type=int, default=0, help="이 번호의 발부터 (서버를 다시 켤 때)"
    )
    p.add_argument("--enemy", default="280,20", help="적 시작 x,z")
    p.add_argument(
        "--route", default=None, help="지형 조사: 'x,z;x,z' 경로를 따라 달리기만 함 (사격 없음)"
    )
    return p.parse_args()


ARGS = parse()
RUN = time.strftime("%Y%m%d_%H%M%S")
ELS = [float(v) for v in ARGS.el.split(",")]
RELS = [float(v) for v in ARGS.rel.split(",")] if ARGS.rel else [None]
WS = [float(v) for v in ARGS.ws.split(",")]
AZS = [float(v) for v in ARGS.az.split(",")]
SPOTS = (
    [tuple(float(v) for v in sp.split(",")) for sp in ARGS.spots.split(";")]
    if ARGS.spots
    else [None]
)
ROUTE = (
    [tuple(float(v) for v in sp.split(",")) for sp in ARGS.route.split(";")] if ARGS.route else []
)
PLAN = [
    (el, rel, w, az, sp)
    for sp in SPOTS
    for w in WS
    for rel in RELS
    for az in AZS
    for el in ELS
    for _ in range(ARGS.n)
]
AIMPTS = (
    [tuple(float(v) for v in a.split(",")) for a in ARGS.aimpts.split(";")] if ARGS.aimpts else []
)
if AIMPTS:
    PLAN = [(pt, None, 0.0, None, sp) for sp in SPOTS for pt in AIMPTS for _ in range(ARGS.n)]
if ROUTE:
    PLAN = []
ENDS = ((40.0, 40.0), (260.0, 260.0))  # E3 왕복 주행 양 끝 (대각선)
SX, SZ = (float(v) for v in ARGS.start.split(","))
EX, EZ = (float(v) for v in ARGS.enemy.split(","))
CENTER = (150.0, 150.0)
ATT_STILL = (
    0.01  # 차체 자세가 /info 3번 연속 이 안에서 안 변해야 쏨 (E4: 흔들리던 1발만 0.8 m 오차)
)

INFO_CSV = DATA / f"info_{RUN}.csv"
RAW = DATA / f"raw_{RUN}.jsonl"
SHOTS = DATA / "shots.csv"
STRAY = DATA / "stray_bullets.csv"

lock = threading.Lock()
S = {
    "info": None, "info_wall": None, "info_prev": None, "act_dt": [], "last_act": None,
    "i": ARGS.start_i, "phase": "wait_init", "stable": 0, "prev_tur": None, "t_phase": None,
    "shot": None, "raw_info_n": 0, "att": [], "shift": {}, "dbg": 0.0, "drive_t0": None, "fire_wall": 0.0, "apos": [],
}  # fmt: skip


def adiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def append(path, row, cols=None):
    cols = cols or list(row)
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        if new:
            w.writeheader()
        w.writerow(row)


def raw(kind, data):
    with open(RAW, "a", encoding="utf-8") as f:
        f.write(json.dumps({"kind": kind, "wall": time.time(), "data": data}) + "\n")


def sim_now():
    """마지막 /info time + 그 뒤 흐른 벽시계 (시뮬레이터 1배속 가정)"""
    if S["info"] is None:
        return None
    return S["info"].get("time", 0.0) + (time.time() - S["info_wall"])


def own_velocity():
    """/get_action 위치 두 틱 차이 (벽시계 기준). /info는 최대 0.5초 늦어 주행 중에 못 씀"""
    if len(S["apos"]) < 2:
        return (0.0, 0.0, 0.0)
    (wa, *pa), (wb, *pb) = S["apos"][-2], S["apos"][-1]
    return tuple((b - a) / max(wb - wa, 1e-3) for a, b in zip(pa, pb))


def bearing(frm, to):
    return math.degrees(math.atan2(to[0] - frm[0], to[1] - frm[1])) % 360.0


def target(el, rel, az, spot=None):
    inf = S["info"]
    if isinstance(el, tuple):  # 히트박스: 적 기준 겨냥점
        lat, hgt = el
        e, o = inf["enemyPos"], inf["playerPos"]
        b = math.radians(bearing((o["x"], o["z"]), (e["x"], e["z"])))
        pt = (e["x"] + lat * math.cos(b), e["y"] + hgt, e["z"] - lat * math.sin(b))
        sol = aim_at(
            pt, (o["x"], o["y"], o["z"]), inf["playerBodyX"], inf["playerBodyY"], inf["playerBodyZ"]
        )
        return sol if sol else (math.degrees(b), 0.0)
    if ARGS.inward:
        pp = inf["playerPos"]
        az = bearing(spot or (pp["x"], pp["z"]), CENTER) + az
    if rel is not None:
        az = inf["playerBodyX"] + rel
    az %= 360.0
    if ARGS.el_frame == "hull":
        el = reported_elevation(az, el, inf["playerBodyX"], inf["playerBodyY"], inf["playerBodyZ"])
    return az, el


def attitude_still():
    a = S["att"][-3:]
    return len(a) == 3 and all(abs(adiff(x[i], a[0][i])) < ATT_STILL for x in a for i in (0, 1))


def axis_cmd(err, rate_pos, rate_neg, keys, dt, tol):
    if abs(err) < tol:
        return {"command": "", "weight": 0.0}
    rate = rate_pos if err > 0 else rate_neg
    w = min(1.0, max(0.1, abs(err) / (rate * dt) * 0.8))
    return {"command": keys[0] if err > 0 else keys[1], "weight": round(w, 3)}


app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)


@app.route("/init", methods=["GET"])
def init():
    with lock:
        S["phase"] = "settle" if S["i"] < len(PLAN) or ROUTE else "done"
        S["t_phase"] = time.time()
        S["drive_t0"] = None
        if S["shot"] is not None:  # 비행 중 재시작: 그 발은 다시 쏜다
            S["shot"] = None
    print(f"[init] run {RUN}, 남은 발 {len(PLAN) - S['i']}")
    return jsonify({
        "startMode": "start", "blStartX": SX, "blStartY": 10, "blStartZ": SZ,
        "rdStartX": EX, "rdStartY": 10, "rdStartZ": EZ, "trackingMode": True,
        "detectMode": False, "logMode": True, "stereoCameraMode": False,
        "enemyTracking": False, "saveSnapshot": False, "saveLog": False,
        "saveLidarData": False, "lux": 30000, "destoryObstaclesOnHit": False,
    })  # fmt: skip


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@app.route("/info", methods=["POST"])
def info():
    d = request.get_json(force=True) or {}
    now = time.time()
    with lock:
        if S["raw_info_n"] < 3:
            S["raw_info_n"] += 1
            raw("info", {k: v for k, v in d.items() if k != "lidarPoints"})
        if S["info"] and d.get("time", 0) < S["info"].get("time", 0):
            return jsonify({"status": "success", "message": "Data received"})
        S["info_prev"], S["info"], S["info_wall"] = S["info"], d, now
        S["att"] = (S["att"] + [(d.get("playerBodyY", 0.0), d.get("playerBodyZ", 0.0))])[-5:]
        shot = S["shot"]["shot_id"] if S["shot"] else ""
    pp = d.get("playerPos") or {}
    append(INFO_CSV, {
        "wall": now, "time": d.get("time"), "shot_id": shot, "x": pp.get("x"), "y": pp.get("y"),
        "z": pp.get("z"), "speed": d.get("playerSpeed"), "tur_x": d.get("playerTurretX"),
        "tur_y": d.get("playerTurretY"), "body_x": d.get("playerBodyX"),
        "body_y": d.get("playerBodyY"), "body_z": d.get("playerBodyZ"),
    })  # fmt: skip
    return jsonify({"status": "success", "message": "Data received"})


@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True) or {}
    now = time.time()
    act = {
        "moveWS": {"command": "STOP", "weight": 1.0},
        "moveAD": {"command": "", "weight": 0.0},
        "turretQE": {"command": "", "weight": 0.0},
        "turretRF": {"command": "", "weight": 0.0},
        "fire": False,
    }
    with lock:
        if S["last_act"]:
            S["act_dt"] = (S["act_dt"] + [now - S["last_act"]])[-50:]
        S["last_act"] = now
        if S["info"] is None or S["phase"] == "done":
            return jsonify(act)
        if S["phase"] == "wait_init":  # 이미 돌고 있는 판에 서버만 새로 켬: 재시작 없이 이어서
            S["phase"], S["t_phase"] = "settle", now
            print("[attach] /init 없이 진행 중인 판에 붙음")
        dt = sorted(S["act_dt"])[len(S["act_dt"]) // 2] if S["act_dt"] else 0.2
        pos = d.get("position") or {}
        if "x" in pos:
            S["apos"] = (S["apos"] + [(now, pos["x"], pos["y"], pos["z"])])[-5:]
        here = (pos.get("x", 0.0), pos.get("z", 0.0))
        heading = S["info"]["playerBodyX"]
        speed = abs(S["info"].get("playerSpeed", 0.0))
        tur = d.get("turret") or {}
        tx, ty = tur.get("x", S["info"]["playerTurretX"]), tur.get("y", S["info"]["playerTurretY"])
        phase = S["phase"]

        cur = PLAN[S["i"]] if S["i"] < len(PLAN) else None

        def turn_to(goal_heading):
            e = adiff(goal_heading, heading)
            w = min(1.0, max(0.1, abs(e) / (40.0 * dt) * 0.8))
            act["moveAD"] = (
                {"command": "D" if e > 0 else "A", "weight": round(w, 3)}
                if abs(e) >= 0.5
                else act["moveAD"]
            )
            return e

        def aim():
            el, rel, _, az, sp = cur
            az_goal, el_goal = target(el, rel, az, sp)
            ey, ep = adiff(az_goal, tx), el_goal - ty
            act["turretQE"] = axis_cmd(ey, YAW_RATE, YAW_RATE, "EQ", dt, YAW_TOL)
            act["turretRF"] = axis_cmd(ep, PITCH_UP, PITCH_DOWN, "RF", dt, PITCH_TOL)
            return az_goal, el_goal, ey, ep

        def start_shot():
            c = PLAN[S["i"]]
            if c[2] > 0:
                return "goto"
            if c[4] is not None and math.dist(S["shift"].get(c[4], c[4]), here) > 2.0:
                return "spot"
            return "aim"

        if phase == "settle":  # 재시작 직후 착지·정지 대기
            if now - S["t_phase"] > 3.0:
                if ROUTE:
                    S["phase"], S["t_phase"], S["ri"] = "route", now, 0
                elif PLAN:
                    S["phase"], S["t_phase"], S["stable"] = start_shot(), now, 0
        elif phase == "route":  # 지형 조사: 경로점을 차례로 (자세는 info csv에 남음)
            if S["ri"] >= len(ROUTE):
                if speed < 0.3:
                    S["phase"] = "done"
                    print("[done] 조사 경로 끝")
            else:
                wp = ROUTE[S["ri"]]
                if math.dist(wp, here) < 6.0:
                    S["ri"] += 1
                    print(f"[route] {S['ri']}/{len(ROUTE)} {here}")
                else:
                    e = turn_to(bearing(here, wp))
                    act["moveWS"] = (
                        {"command": "W", "weight": 0.5}
                        if abs(e) < 15
                        else {"command": "STOP", "weight": 1.0}
                    )
        elif phase == "spot":  # E4/E5: 사격 자리로 가서 멈춤
            sp = S["shift"].get(cur[4], cur[4])
            if math.dist(sp, here) < 2.0:
                if speed < 0.05:
                    S["phase"], S["t_phase"], S["stable"] = "aim", now, 0
            else:
                e = turn_to(bearing(here, sp))
                dist = math.dist(sp, here)
                w = 0.6 if dist > 20 else 0.25
                act["moveWS"] = (
                    {"command": "W", "weight": w}
                    if abs(e) < 10
                    else {"command": "STOP", "weight": 1.0}
                )
        elif phase == "goto":  # E3: 가까운 왕복 끝점으로 이동
            end = min(ENDS, key=lambda e: math.dist(e, here))
            if math.dist(end, here) < 8.0:
                if speed < 0.3:
                    S["phase"], S["t_phase"] = "hull", now
            else:
                e = turn_to(bearing(here, end))
                act["moveWS"] = (
                    {"command": "W", "weight": 0.6}
                    if abs(e) < 10
                    else {"command": "STOP", "weight": 1.0}
                )
        elif phase == "hull":  # E3: 반대쪽 끝을 향해 차체 맞추기 (정지 상태)
            far = max(ENDS, key=lambda e: math.dist(e, here))
            if abs(turn_to(bearing(here, far))) < 0.5 and speed < 0.3:
                S["phase"], S["t_phase"] = "drive", now
                S["run_from"] = here
        elif phase == "drive":  # E3: 직진 가속하면서 포신 맞춤 -> 사격
            act["moveWS"] = {"command": "W", "weight": cur[2]}
            az_goal, el_goal, ey, ep = aim()
            prev = S["prev_tur"]
            S["prev_tur"] = (tx, ty)
            run = math.dist(here, S.get("run_from", here))
            ytol = (
                2.5 if run < 200 else 6.0
            )  # 주행 중엔 최소 회전 한 틱이 2°를 넘어 1°에 못 맞춤. 실제 각도는 기록됨
            if now - S["t_phase"] > ARGS.accel and abs(ey) < ytol and abs(ep) < PITCH_TOL and prev:
                fire(act, d, now, dt, az_goal, el_goal, tx, ty, False, cur)
        elif phase == "aim":
            az_goal, el_goal, ey, ep = aim()
            prev = S["prev_tur"]
            still = (
                prev is not None and abs(adiff(tx, prev[0])) < STILL and abs(ty - prev[1]) < STILL
            )
            S["prev_tur"] = (tx, ty)
            tol = (
                YAW_TOL if now - S["t_phase"] < 10.0 else 1.6
            )  # 최소 회전 한 틱(약 2.1°) 때문에 ±1° 언저리에서 흔들리면 넓힘
            act["turretQE"] = axis_cmd(ey, YAW_RATE, YAW_RATE, "EQ", dt, tol)
            if now - S["dbg"] > 10.0:
                S["dbg"] = now
                print(
                    f"[aim] {S['i']} ey={ey:+.2f} ep={ep:+.2f} still={still} att={attitude_still()} t={now - S['t_phase']:.0f}s"
                )
            ok = (
                abs(ey) < tol
                and abs(ep) < PITCH_TOL
                and speed < SPEED_TOL
                and still
                and attitude_still()
            )
            S["stable"] = S["stable"] + 1 if ok else 0
            if (
                cur[4] is not None and now - S["t_phase"] > 12.0 and not attitude_still()
            ):  # 차체가 떨려 안 멈춤: 5 m 앞으로 옮김
                h = math.radians(heading)
                S["shift"][cur[4]] = (here[0] + 5 * math.sin(h), here[1] + 5 * math.cos(h))
                S["phase"], S["t_phase"] = "spot", now
                print(f"[shift] 차체 떨림 -> {S['shift'][cur[4]]}")
                return jsonify(act)
            stuck = now - S["t_phase"] > 25.0 and still  # 한계에 걸려 못 움직임
            timed_out = (now - S["t_phase"] > 25.0 and abs(ey) < 1 and abs(ep) < 1) or stuck
            if S["stable"] >= STABLE_TICKS or timed_out:
                fire(act, d, now, dt, az_goal, el_goal, tx, ty, timed_out, cur)
        elif phase == "flying":
            if now - S["t_phase"] > TIMEOUT:
                finish({"x": "", "y": "", "z": "", "hit": "NONE"}, now, note="timeout")
                S["phase"], S["t_phase"] = "quarantine", now
        elif phase == "quarantine":
            if now - S["t_phase"] > QUARANTINE:
                S["phase"], S["t_phase"] = "next", now
        elif phase == "next" and now - S["t_phase"] > 0.5 and now - S["fire_wall"] > RELOAD:
            if S["i"] >= len(PLAN):
                S["phase"] = "done"
                print(f"[done] {len(PLAN)}발 끝")
            else:
                S["phase"], S["t_phase"], S["stable"] = start_shot(), now, 0
    return jsonify(act)


def fire(act, d, now, dt, az_goal, el_goal, tx, ty, timed_out, cur):
    act["turretQE"] = {"command": "", "weight": 0.0}
    act["turretRF"] = {"command": "", "weight": 0.0}
    act["fire"] = True
    vx, vy, vz = own_velocity()
    inf = S["info"]
    pos = d.get("position") or inf.get("playerPos") or {}
    _, rel, w, _, sp = cur
    S["shot"] = {
        "shot_id": f"{ARGS.exp}-{RUN}-{S['i']:03d}", "exp": ARGS.exp, "run": RUN,
        "cmd_time": round(sim_now(), 4), "fire_time": "", "tick_dt": round(dt, 4),
        "cmd_wall": round(now, 4), "own_x": pos.get("x"), "own_y": pos.get("y"), "own_z": pos.get("z"),
        "own_vx": round(vx, 4), "own_vy": round(vy, 4), "own_vz": round(vz, 4),
        "own_speed": inf.get("playerSpeed"), "hull_pitch": inf.get("playerBodyY"),
        "hull_roll": inf.get("playerBodyZ"), "hull_yaw": inf.get("playerBodyX"),
        "cmd_azimuth": round(az_goal, 4), "cmd_elevation": el_goal,
        "actual_azimuth": tx, "actual_elevation": ty,
        "note": " ".join(x for x in ("timeout_aim" if timed_out else "", f"rel={rel}" if rel is not None else "", f"w={w}" if w else "", f"spot={sp[0]:.0f},{sp[1]:.0f}" if sp else "", f"el_{ARGS.el_frame}={cur[0]}" if ARGS.el_frame == "hull" else "", enemy_note(cur[0])) if x),
    }  # fmt: skip
    S["phase"], S["t_phase"], S["fire_wall"] = "flying", now, now
    print(
        f"[fire] {S['shot']['shot_id']} el={ty:.3f} az={tx:.3f} v=({vx:.2f},{vz:.2f}) {S['shot']['note']}"
    )


def enemy_note(el):
    if not isinstance(el, tuple):
        return ""
    i = S["info"]
    e = i["enemyPos"]
    return f"aim={el[0]},{el[1]} enemy={e['x']:.3f},{e['y']:.3f},{e['z']:.3f},{i['enemyBodyX']:.2f},{i['enemyBodyY']:.2f},{i['enemyBodyZ']:.2f},hp{i['enemyHealth']:.0f}"


def finish(b, now, note=""):
    sh = S["shot"]
    sh.update({
        "impact_time": round(sim_now(), 4) if b.get("hit") != "NONE" else "",
        "impact_wall": round(now, 4) if b.get("hit") != "NONE" else "",
        "impact_x": b.get("x"), "impact_y": b.get("y"), "impact_z": b.get("z"),
        "impact_object": b.get("hit"), "note": (sh["note"] + " " + note).strip(),
    })  # fmt: skip
    append(SHOTS, sh, SHOT_COLS)
    print(f"[hit] {sh['shot_id']} -> {b.get('hit')} ({b.get('x')}, {b.get('y')}, {b.get('z')})")
    S["shot"] = None
    S["i"] += 1


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    b = request.get_json(force=True) or {}
    now = time.time()
    with lock:
        raw("bullet", b)
        if S["phase"] == "flying" and S["shot"]:
            finish(b, now)
            S["phase"], S["t_phase"] = "next", now
        else:
            append(STRAY, {"wall": now, "run": RUN, "phase": S["phase"], **b})
            print(f"[stray] {b}")
    return jsonify({"status": "OK"})


@app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"status": "OK"})


@app.route("/<path:other>", methods=["GET", "POST"])
def other(other):
    raw(f"endpoint:{other}", request.get_json(silent=True))
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(
        f"[ballistics] {ARGS.exp} run {RUN}: {len(PLAN)}발, el={ELS}, rel={RELS}, aimpts={len(AIMPTS)}"
    )
    app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False, threaded=True)
