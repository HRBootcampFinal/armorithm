# ============================================================
# 셀46-3: experiments/planning/m5/measure_m5.py  (M5-1 실측 서버: 물체 크기 + 원거리 포탄, 한 판에 같이)
#  - 왜
#      1) M5 맵에 쓸 House002, Tree004 의 가로세로를 모름 (Rock002 는 M3 실측 5.0 x 4.0)
#         -> 시뮬레이터가 맵을 열면 /update_obstacle 로 보내 주는 상자를 받아 적음 (M4 measure_map 과 같은 방법)
#      2) 포탄 모델은 84 m 안 포탄으로만 맞춤 -> 원거리(최대 사거리, 포신 각도별 비거리)를 모름
#         -> 적 전차가 평평한 사격 줄에서 포신 각도를 바꿔 가며 쏘고, 떨어진 자리와 시간을 적음
#      (포탑 좌우 약 40°/s, 포신 -5° ~ +10° 는 셀37 에서 이미 잼. 여기서 포신을 돌리는 기록으로 다시 확인만 함)
#  - 왜 적 전차가 쏘나: M4 에서 실제로 포탄 결과(/update_bullet)를 받아 본 길이 Versus 모드의 적 서버(5100) 뿐
#  - 배치: 적 (20, 20) -> 60° 방향 사격 줄 (230 m 가 높이 ±3 m 안), 우리 (280, 30) 은 서 있기만 함 (사격 줄에서 120 m 밖)
#  - 순서: 포신을 (60°, PITCHES[i]) 로 맞춤 -> 쏨 -> 포탄 결과를 기다림 (최대 WAIT 초) -> 다음 각도
#          RELOAD 초 안에는 다시 안 쏨. 결과가 안 오면 같은 각도로 한 번 더
#  - 결과
#      data/maps/m5_measure_boxes.json        상자 8개 (시뮬레이터 실측)
#      logs/M5/m5_1_objects_<시각>.json        종류·돌림별 가로세로 + 높이(.map y 기준)
#      logs/M5/m5_1_shells_<시각>.csv          발마다: 목표·실제 포신, 쏜 자리, 떨어진 자리, 걸린 시간
#      logs/M5/m5_1_ticks_<시각>.csv           틱마다 적 포신 (회전 속도 확인용)
#      data/m5_ballistics.json                 맞춘 포탄 모델 (tank_autonomy.decide.planning.m5.ballistics.load 가 씀)
#  - 실행: python -m experiments.planning.m5.measure_m5      (기록만 다시 맞추기: python -m experiments.planning.m5.measure_m5 fit <shells csv>)
#          시뮬레이터: Mode = Versus -> Load Map(m5_measure.map) -> Start -> "[측정 끝]" 이 나오면 Ctrl+C
# ============================================================
import csv
import json
import logging
import math
import pathlib
import sys
import threading
import time
from collections import defaultdict
from datetime import datetime

from flask import Flask, jsonify, request
from werkzeug.serving import make_server

from experiments.planning.m4.measure_map import match, parse
from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.m5 import ballistics as bl

PLAYER_PORT, ENEMY_PORT = 5000, 5100
MAP = ROOT / "data" / "maps" / "m5_measure.map"
BOXES = ROOT / "data" / "maps" / "m5_measure_boxes.json"
LOGS = ROOT / "logs" / "M5"
RED, BLUE = (20.0, 20.0), (280.0, 30.0)
FIRE_YAW = 60.0
PITCHES = [
    -2.0,
    0.0,
    2.0,
    4.0,
    6.0,
    8.0,
    10.0,
    10.0,
    8.0,
    6.0,
    4.0,
    2.0,
    0.0,
    -2.0,
]  # 같은 각도 두 번 (오르내리며)
YAW_TOL, PITCH_TOL = 1.0, 0.3  # 이 안이면 쏨 (°)
STEADY = 2  # 오차 안이 이만큼(틱) 이어져야 쏨
AIM_MAX = 15.0  # 이만큼(초) 맞춰도 안 되면 그 자리에서 쏨 (실제 각도를 적으니 결과는 씀)
RELOAD = 6.5  # 쏜 뒤 다음 발사까지 (초, M4 적 서버 6.0 으로 문제없었음)
WAIT = 10.0  # 포탄 결과를 기다리는 최대 시간 (초). 250 m 를 60 m/s 면 약 4.5 초
TICK = 0.6
YAW_RATE, UP_RATE, DOWN_RATE = 40.0, 6.0, 3.5  # 셀37 실측 (°/s), 명령 세기 계산에만 씀
HALF_H = {"House002": 5.00, "Tree004": 1.52}  # .map y - 땅 높이 = 반 높이

STAMP = datetime.now().strftime("%m%d_%H%M%S")
LOGS.mkdir(parents=True, exist_ok=True)
LOCK = threading.Lock()


def adiff(a, b):
    return (a - b + 180) % 360 - 180


class Run:
    def __init__(self):
        self.T = get_terrain()
        self.reset()

    def reset(self):
        self.i = 0  # 지금 쏠 각도 번호
        self.phase = "aim"  # aim -> wait -> (다음) ... -> done
        self.t_aim = None
        self.steady = 0
        self.last_fire = -1e9
        self.retry = False
        self.shots = []  # 발마다 기록
        self.pending = None  # 결과를 기다리는 발
        self.pose = None  # (x, y, z, 포신 좌우, 포신 위아래)
        self.ticks = []
        self.objects_done = False

    # ---------------- 물체 크기 ----------------
    def obstacles(self, data):
        boxes = parse(data)
        if not boxes or self.objects_done:
            return
        objs = json.loads(MAP.read_text(encoding="utf-8"))["obstacles"]
        if isinstance(data, dict) and isinstance(data.get("obstacles"), list) and data["obstacles"]:
            print(f"[물체] 시뮬레이터가 보낸 첫 상자 키: {sorted(data['obstacles'][0].keys())}")
        matched, missing = match(boxes, objs)
        print(
            f"[물체] 상자 {len(boxes)}개 받음 / 맵 물체 {len(objs)}개 중 짝지음 {len(objs) - len(missing)}개"
        )
        if missing:
            print(f"  못 찾은 것: {missing} -> m5_measure.map 을 연 게 맞는지 확인")
            return
        rows = defaultdict(list)
        for o, b in zip(objs, matched):
            kind = o["prefabName"].rsplit("_", 1)[0]
            r = o["rotation"]
            rot = round(math.degrees(2 * math.atan2(r["y"], r["w"]))) % 180
            rows[(kind, rot)].append(
                {
                    "name": o["prefabName"],
                    "x_w": round(b[1] - b[0], 2),
                    "z_w": round(b[3] - b[2], 2),
                    "dx": round((b[0] + b[1]) / 2 - o["position"]["x"], 2),
                    "dz": round((b[2] + b[3]) / 2 - o["position"]["z"], 2),
                }
            )
        out = {}
        for (kind, rot), v in sorted(rows.items()):
            xw, zw = sum(q["x_w"] for q in v) / len(v), sum(q["z_w"] for q in v) / len(v)
            print(
                f"  {kind:9s} 돌림 {rot:3d}° : x폭 {xw:5.2f}  z폭 {zw:5.2f}  (개별 {[(q['x_w'], q['z_w']) for q in v]})  높이 약 {2 * HALF_H[kind]:.1f} m"
            )
            out[f"{kind}_{rot}"] = {
                "x_w": round(xw, 2),
                "z_w": round(zw, 2),
                "height": 2 * HALF_H[kind],
                "each": v,
            }
        BOXES.write_text(
            json.dumps(
                {
                    "boxes": [
                        {
                            "name": o["prefabName"],
                            "x_min": b[0],
                            "x_max": b[1],
                            "z_min": b[2],
                            "z_max": b[3],
                        }
                        for o, b in zip(objs, matched)
                    ]
                },
                indent=1,
            ),
            encoding="utf-8",
        )
        path = LOGS / f"m5_1_objects_{STAMP}.json"
        path.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        self.objects_done = True
        print(f"[물체 끝] {path.name}, {BOXES.name} 저장")

    # ---------------- 포탄 ----------------
    def turret_cmd(self, goal_p):
        _, _, _, yaw, pit = self.pose
        ey, ep = adiff(FIRE_YAW, yaw), goal_p - pit
        qe = rf = ""
        qw = rw = 0.0
        if abs(ey) > YAW_TOL * 0.6:
            qe, qw = (
                ("E" if ey > 0 else "Q"),
                round(min(1.0, max(0.15, abs(ey) / (YAW_RATE * TICK))), 3),
            )
        if abs(ep) > PITCH_TOL * 0.6:
            per = (UP_RATE if ep > 0 else DOWN_RATE) * TICK
            rf, rw = ("R" if ep > 0 else "F"), round(min(1.0, max(0.15, abs(ep) / per)), 3)
        return (qe, qw, rf, rw), ey, ep

    def step(self, now):
        """적 한 틱 -> (QE, 세기, RF, 세기, 쏘기)"""
        if self.phase == "done" or self.pose is None:
            return "", 0.0, "", 0.0, False
        goal_p = PITCHES[self.i]
        if self.phase == "wait":
            if self.pending is None:  # 결과 받음
                self.next(now)
            elif now - self.pending["t_fire"] > WAIT:
                print(
                    f"  [{self.i + 1}] {goal_p:+.0f}° 포탄 결과가 {WAIT:.0f}초 안에 안 옴"
                    + (" -> 다음 각도로" if self.retry else " -> 한 번 더 쏨")
                )
                self.pending["result"] = "결과 없음"
                self.shots.append(self.pending)
                self.pending = None
                if self.retry:
                    self.next(now)
                else:
                    self.retry, self.phase, self.t_aim, self.steady = True, "aim", now, 0
            return "", 0.0, "", 0.0, False
        if self.t_aim is None:
            self.t_aim = now
        (qe, qw, rf, rw), ey, ep = self.turret_cmd(goal_p)
        ok = abs(ey) <= YAW_TOL and abs(ep) <= PITCH_TOL
        self.steady = self.steady + 1 if ok else 0
        late = now - self.t_aim > AIM_MAX
        if (self.steady >= STEADY or late) and now - self.last_fire >= RELOAD:
            x, y, z, yaw, pit = self.pose
            self.pending = {
                "n": self.i + 1,
                "goal": goal_p,
                "yaw": round(yaw, 2),
                "pitch": round(pit, 2),
                "x": round(x, 2),
                "y": round(y, 3),
                "z": round(z, 2),
                "ground": round(self.T.height(x, z), 3),
                "t_fire": now,
                "note": "목표 못 맞춤" if not ok else "",
            }
            self.last_fire, self.phase = now, "wait"
            print(
                f"  [{self.i + 1}/{len(PITCHES)}] 발사: 포신 좌우 {yaw:.1f}° 위아래 {pit:+.2f}° (목표 {goal_p:+.0f}°){' / 목표 못 맞춤' if not ok else ''}"
            )
            return "", 0.0, "", 0.0, True
        return qe, qw, rf, rw, False

    def next(self, now):
        self.i += 1
        self.retry, self.t_aim, self.steady = False, None, 0
        if self.i >= len(PITCHES):
            self.phase = "done"
            self.finish()
        else:
            self.phase = "aim"

    def bullet(self, data, now):
        print(f"[포탄] {data}")
        if self.pending is None or not isinstance(data, dict):
            return
        s = self.pending
        try:
            ix, iy, iz = float(data["x"]), float(data["y"]), float(data["z"])
        except (KeyError, TypeError, ValueError):
            s["result"] = f"자리 없음 {data}"
            self.shots.append(s)
            self.pending = None
            return
        s.update(
            result=data.get("hit"),
            ix=ix,
            iy=iy,
            iz=iz,
            t=round(now - s["t_fire"], 3),
            far=round(math.hypot(ix - s["x"], iz - s["z"]), 2),
            dy=round(iy - s["ground"], 3),
        )  # 땅(DEM) 기준: 계획 쪽도 DEM 만 앎
        print(
            f"  -> {s['result']} / 수평 {s['far']:.1f} m / 높이 변화 {s['dy']:+.2f} m / {s['t']:.2f}초"
        )
        self.shots.append(s)
        self.pending = None

    def finish(self):
        cols = [
            "n",
            "goal",
            "yaw",
            "pitch",
            "x",
            "y",
            "z",
            "ground",
            "result",
            "ix",
            "iy",
            "iz",
            "far",
            "dy",
            "t",
            "note",
        ]
        path = LOGS / f"m5_1_shells_{STAMP}.csv"
        with open(path, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.DictWriter(fp, cols, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.shots)
        with open(LOGS / f"m5_1_ticks_{STAMP}.csv", "w", newline="", encoding="utf-8-sig") as fp:
            csv.writer(fp).writerows([["t", "x", "z", "yaw", "pitch"], *self.ticks])
        print(f"\n[측정 끝] {path.name}")
        fit_log(path)
        print("  Ctrl+C 로 끄면 됩니다")


def fit_log(path):
    """포탄 기록 csv -> 포탄 모델 맞춤, 저장, 출력. 셀46-4: 늦게 온 결과가 많아서 속도는 떨어진 자리로만 구함 (ballistics.fit)"""
    with open(path, encoding="utf-8-sig") as fp:
        rows = [r for r in csv.DictReader(fp) if r["far"] and r["result"] != "blue"]
    good = [
        {
            "x": float(r["far"]),
            "dy": float(r["dy"]),
            "pitch": float(r["pitch"]),
            "t": float(r["t"]) if r["t"] else None,
        }
        for r in rows
    ]
    try:
        sh, res = bl.fit(good)
    except ValueError as e:
        print(f"  포탄 모델 못 맞춤: {e}")
        return None
    late = sum(r["late"] for r in res)
    bl.save(sh, res, {"log": pathlib.Path(path).name, "late_results": late})
    print(
        f"  포탄 모델: 포구 속도 {sh.v:.1f} m/s (g {sh.g:.2f} 가정), 포구 높이 {sh.muzzle_h:.2f} m, 지연 {sh.lag:.2f}초 ({len(good)}발, 늦게 온 결과 {late}발)"
    )
    print(
        "  발마다 오차 (포신 °, 높이 m, 시간 초):",
        [(r["pitch"], r["dy_err"], r["t_err"]) for r in res],
    )
    print("  높이 차이(우리 - 적 발밑) -> 포신 +10° 최대 사거리:", bl.range_table(sh))
    print(f"  저장: {bl.FIT_PATH}")
    return sh


R = Run()
player, enemy = Flask("m5_player"), Flask("m5_enemy")
STOP = {"command": "STOP", "weight": 1.0}
NONE = {"command": "", "weight": 0.0}


@player.route("/init", methods=["GET"])
def init():
    T = R.T
    with LOCK:
        R.reset()
    print(
        f"[init] 적 {RED} -> {FIRE_YAW:.0f}° 사격 줄 / 우리 {BLUE} 정지 / 각도 {len(PITCHES)}발: {PITCHES}"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": BLUE[0],
            "blStartY": round(T.height(*BLUE) + 1.5, 2),
            "blStartZ": BLUE[1],
            "rdStartX": RED[0],
            "rdStartY": round(T.height(*RED) + 1.5, 2),
            "rdStartZ": RED[1],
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


@player.route("/get_action", methods=["POST"])
def player_action():
    return jsonify(
        {"moveWS": STOP, "moveAD": NONE, "turretQE": NONE, "turretRF": NONE, "fire": False}
    )


@player.route("/update_obstacle", methods=["POST"])
@enemy.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    with LOCK:
        R.obstacles(request.get_json(force=True, silent=True) or {})
    return jsonify({"status": "success"})


@enemy.route("/get_action", methods=["POST"])
def enemy_action():
    d = request.get_json(force=True, silent=True) or {}
    now = time.time()
    try:
        p, tur = d["position"], d["turret"]
        pose = (
            float(p["x"]),
            float(p.get("y", 0.0)),
            float(p["z"]),
            float(tur["x"]) % 360,
            float(tur.get("y", 0.0)),
        )
    except (KeyError, TypeError, ValueError, AttributeError):
        return jsonify(
            {"moveWS": STOP, "moveAD": NONE, "turretQE": NONE, "turretRF": NONE, "fire": False}
        )
    with LOCK:
        R.pose = pose
        R.ticks.append(
            [
                round(now, 3),
                round(pose[0], 2),
                round(pose[2], 2),
                round(pose[3], 2),
                round(pose[4], 2),
            ]
        )
        qe, qw, rf, rw, fire = R.step(now)
    return jsonify(
        {
            "moveWS": STOP,
            "moveAD": NONE,
            "turretQE": {"command": qe, "weight": qw},
            "turretRF": {"command": rf, "weight": rw},
            "fire": fire,
        }
    )


@player.route("/update_bullet", methods=["POST"])
@enemy.route("/update_bullet", methods=["POST"])
def update_bullet():
    with LOCK:
        R.bullet(request.get_json(force=True, silent=True), time.time())
    return jsonify({"status": "success"})


@player.route("/start", methods=["GET"])
@enemy.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@player.route("/<path:_any>", methods=["GET", "POST"])
@enemy.route("/<path:_any>", methods=["GET", "POST"])
def other(_any):
    return jsonify({"status": "success", "control": ""})


def serve(app, port):
    s = make_server("0.0.0.0", port, app, threaded=True)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    return s


if (
    __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[1] == "fit"
):  # 다시 맞추기: python -m experiments.planning.m5.measure_m5 fit logs/M5/m5_1_shells_<시각>.csv
    fit_log(sys.argv[2])
elif __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    servers = [serve(player, PLAYER_PORT), serve(enemy, ENEMY_PORT)]
    print(f"[M5-1 실측] 우리 서버 {PLAYER_PORT}, 적 서버 {ENEMY_PORT}")
    print(
        "  시뮬레이터: Mode = Versus -> Load Map(m5_measure.map) -> Start / 약 3분 뒤 '[측정 끝]' 이 나오면 Ctrl+C"
    )
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for s in servers:
            s.shutdown()
