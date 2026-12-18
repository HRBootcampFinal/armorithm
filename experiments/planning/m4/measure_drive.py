# ============================================================
# 셀43-4: experiments/planning/m4/measure_drive.py  (M4-2 측정 주행: 달리면서 꺾기 + 물속 속도)
#  - 왜
#      1) M4는 적을 만나도 안 멈추고 진지로 꺾어야 함. M3 주행은 크게 꺾을 때 STOP 하고 제자리 회전했음
#         -> W 와 A/D 를 같이 줬을 때 속도가 유지되는지, 초당 몇 도 꺾이는지를 재야 주행 코드를 짤 수 있음
#      2) M4는 강을 건넘. 물에서 느려지면 도착 시간 예측이 틀어지고 '적이 쏘기 전에 가나' 판단도 틀어짐
#  - 순서 (전부 자동)
#      강 건너기 3번 (z = 100, 폭 44 m, 깊이 약 4 m: 서 -> 동 -> 서)
#      -> 평지 (x 50~180, z 35~115)에서 꺾기 6번: W 세기 1.0 / 0.5  ×  핸들 세기 1.0 / 0.6 / 0.3
#  - 쓰는 법: 이 서버 실행 -> 시뮬레이터 Load Map(m4_measure.map, 장애물 없는 같은 지형) -> Start
#             "[완료]" 가 뜨면 Ctrl+C. 6분 안팎
#  - 결과: logs/M4/m4_2_drive_<시각>.csv (/info 한 번에 한 줄) + .json (요약)
#  - 시각은 /info 의 time (시뮬레이터 시계)을 씀: 가짜 시뮬레이터로 빠르게 돌려 검사할 수 있음
# ============================================================
import csv
import itertools
import json
import logging
import math
import time as wall
from datetime import datetime

from flask import Flask, jsonify, request

from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.common.water import is_water

PORT = 5000
SPAWN = (285.0, 100.0)
LANE_Z = 100.0
WEST_X, EAST_X = (
    135.0,
    284.0,
)  # 서쪽 끝 135: 동쪽으로 건널 때 도움닫기 80 m (가속 중에 물에 들어가면 느려진 건지 구분이 안 됨)
HOME = (58.0, 75.0)  # 꺾기 출발점, 동쪽(90°)을 보고 달림
RUNWAY = 75.0  # 꺾기 전 직선 가속 최대 거리 (m)
TURN_DEG, TURN_SEC = 100.0, 7.0  # 이만큼 꺾였거나 이 시간이 지나면 한 판 끝
TURNS = [
    (1.0, "D", 1.0),
    (1.0, "A", 0.6),
    (1.0, "D", 0.3),
    (0.5, "A", 1.0),
    (0.5, "D", 0.6),
    (0.5, "A", 0.3),
]
PIVOT_RATE = 40.0  # 제자리 회전 °/s (실측)
TICK = 0.55
PHASE_LIMIT = 110.0  # 한 단계 최대 시간
STUCK_SEC = 12.0  # 달리라는데 이만큼 안 움직이면 그 단계는 건너뜀


def adiff(a, b):
    return (a - b + 180) % 360 - 180


def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def pivot(err):
    return (
        "STOP",
        1.0,
        ("D" if err > 0 else "A"),
        max(0.1, min(1.0, abs(err) / (PIVOT_RATE * TICK))),
    )


BRAKE = ("STOP", 1.0, "", 0.0)


def build_steps():
    steps = []
    for k, (hd, x) in enumerate([(270.0, WEST_X), (90.0, EAST_X), (270.0, WEST_X)], 1):
        steps.append({"kind": "face", "name": f"강{k} 방향 맞춤", "heading": hd})
        steps.append({"kind": "cross", "name": f"강{k}", "heading": hd, "x": x})
    for k, (ww, ad, aw) in enumerate(TURNS, 1):
        steps.append({"kind": "goto", "name": f"꺾기{k} 출발점으로", "to": HOME})
        steps.append({"kind": "face", "name": f"꺾기{k} 방향 맞춤", "heading": 90.0})
        steps.append({"kind": "run", "name": f"꺾기{k} 가속", "ww": ww})
        steps.append({"kind": "turn", "name": f"꺾기{k}", "ww": ww, "ad": ad, "aw": aw})
    return steps


class Runner:
    def __init__(self):
        self.steps, self.i = build_steps(), 0
        self.t = None
        self.pos = self.heading = self.speed = None
        self.t_step = self.t_moved = None
        self.mem = {}
        self.rows = []
        self.cmd = BRAKE
        self.done = False
        self.skipped = []
        self.file = self.writer = self.base = None
        self.last_hint = 0.0

    @property
    def step(self):
        return self.steps[self.i]

    def on_info(self, d):
        p = d.get("playerPos") or {}
        self.t = float(d["time"])
        self.pos = (float(p["x"]), float(p["z"]))
        self.heading = float(d["playerBodyX"]) % 360
        self.speed = float(d["playerSpeed"])
        if self.t_step is None:
            self.t_step = self.t_moved = self.t
        if self.done:
            return
        if self.writer is None:
            folder = ROOT / "logs" / "M4"
            folder.mkdir(parents=True, exist_ok=True)
            self.base = folder / f"m4_2_drive_{datetime.now():%m%d_%H%M%S}"
            self.file = open(f"{self.base}.csv", "w", newline="", encoding="utf-8-sig")  # noqa: SIM115
            self.writer = csv.writer(self.file)
            self.writer.writerow(
                ["t", "step", "x", "z", "heading", "speed", "ws", "ws_w", "ad", "ad_w"]
            )
        row = [
            round(self.t, 3),
            self.step["name"],
            round(self.pos[0], 2),
            round(self.pos[1], 2),
            round(self.heading, 2),
            round(self.speed, 3),
            *self.cmd,
        ]
        self.rows.append(row)
        self.writer.writerow(row)

    def next(self, why=""):
        if why:
            print(f"  [건너뜀] {self.step['name']}: {why}")
            self.skipped.append(f"{self.step['name']}: {why}")
        self.i += 1
        self.mem = {}
        self.t_step = self.t_moved = self.t
        if self.i >= len(self.steps):
            self.i = len(self.steps) - 1
            self.done = True
            self.finish()
        else:
            print(f"[{self.i + 1:2d}/{len(self.steps)}] {self.step['name']}")

    def act(self):
        if self.t is None:
            if wall.time() - self.last_hint > 4:
                self.last_hint = wall.time()
                print(
                    "  /info 를 기다리는 중... (계속 이 줄만 뜨면 터미널 내용을 그대로 보내 주세요)"
                )
            return BRAKE
        if self.done:
            return BRAKE
        s, v, el = self.step, abs(self.speed), self.t - self.t_step
        kind = s["kind"]
        if v > 0.7 or kind == "face":
            self.t_moved = self.t
        if el > PHASE_LIMIT:
            self.next(f"{PHASE_LIMIT:.0f}초 초과")
            return BRAKE
        if self.t - self.t_moved > STUCK_SEC:
            if kind == "turn":
                self.mem["end"] = True
            self.next(
                f"{STUCK_SEC:.0f}초 동안 안 움직임 (위치 {self.pos[0]:.0f}, {self.pos[1]:.0f})"
            )
            return BRAKE
        if kind == "face":
            err = adiff(s["heading"], self.heading)
            if v > 0.7:
                return BRAKE
            if abs(err) < 4:
                self.next()
                return BRAKE
            return pivot(err)
        if kind == "cross":
            west = s["heading"] > 180
            if (self.pos[0] < s["x"]) if west else (self.pos[0] > s["x"]):
                self.mem["stop"] = True
            if self.mem.get("stop"):
                if v < 0.7:
                    self.next()
                return BRAKE
            goal = (self.pos[0] + (-25 if west else 25), LANE_Z)  # 차선으로 돌아오게 조금 앞을 봄
            err = adiff(bearing(self.pos, goal), self.heading)
            if abs(err) > 25:
                return BRAKE if v > 0.7 else pivot(err)
            return "W", 1.0, "", 0.0
        if kind == "goto":
            dist = math.dist(self.pos, s["to"])
            if dist < 6:
                if v < 0.7:
                    self.next()
                return BRAKE
            err = adiff(bearing(self.pos, s["to"]), self.heading)
            if abs(err) > (12 if dist > 15 else 30):
                return BRAKE if v > 0.7 else pivot(err)
            if v * v / 50 + v * TICK + 2 > dist:
                return BRAKE
            return "W", (1.0 if dist > 45 else 0.45), "", 0.0
        if kind == "run":
            x0 = self.mem.setdefault("x0", self.pos[0])
            hist = self.mem.setdefault("hist", [])
            hist.append((self.t, v))
            old = [u for tt, u in hist if tt <= self.t - 2.0]
            steady = bool(old) and v > 3 and abs(v - old[-1]) < 0.4
            if steady or self.pos[0] - x0 > RUNWAY:
                self.next()
            return "W", s["ww"], "", 0.0
        if kind == "turn":
            last = self.mem.setdefault("h", self.heading)
            self.mem["turned"] = self.mem.get("turned", 0.0) + abs(adiff(self.heading, last))
            self.mem["h"] = self.heading
            if self.mem["turned"] >= TURN_DEG or el > TURN_SEC:
                self.mem["end"] = True
            if self.mem.get("end"):
                if v < 0.7:
                    self.next()
                return BRAKE
            return "W", s["ww"], s["ad"], s["aw"]
        return BRAKE

    def finish(self):
        if self.file:
            self.file.close()
        summary = summarize(self.rows)
        summary["skipped"] = self.skipped
        if self.base:
            with open(f"{self.base}.json", "w", encoding="utf-8") as f:
                json.dump(summary, f, ensure_ascii=False, indent=2)
        show(summary)
        print(f"[완료] 저장 -> {self.base}.csv / .json\n  Ctrl+C 로 끄면 됩니다")


def summarize(rows):
    T = get_terrain()
    out = {"turns": [], "water": []}
    for k, (ww, ad, aw) in enumerate(TURNS, 1):
        run = [r for r in rows if r[1] == f"꺾기{k} 가속"]
        tr = [r for r in rows if r[1] == f"꺾기{k}" and r[6] == "W" and r[8] == ad]
        if len(run) < 2 or len(tr) < 4:
            continue
        v_in = abs(run[-1][5])
        late = [r for r in tr if r[0] >= tr[0][0] + TICK] or tr  # 명령이 먹는 첫 틱은 빼고
        dt = late[-1][0] - late[0][0]
        turned = sum(abs(adiff(b[4], a[4])) for a, b in itertools.pairwise(late))
        rate = turned / dt if dt > 0 else 0.0
        v = sum(abs(r[5]) for r in late) / len(late)
        out["turns"].append(
            {
                "no": k,
                "ws_weight": ww,
                "steer": ad,
                "steer_weight": aw,
                "speed_in": round(v_in, 1),
                "speed_turning": round(v, 1),
                "speed_min": round(min(abs(r[5]) for r in late), 1),
                "deg_per_s": round(rate, 1),
                "radius_m": round(v / math.radians(rate), 1) if rate > 1 else None,
            }
        )
    for k in (1, 2, 3):
        cr = [r for r in rows if r[1] == f"강{k}" and r[6] == "W"]
        if not cr:
            continue
        wet = [r for r in cr if is_water(r[2], r[3])]
        dry = [r for r in cr if not is_water(r[2], r[3])]

        def mean(a):
            return round(sum(abs(r[5]) for r in a) / len(a), 1) if a else None

        sec = sum(b[0] - a[0] for a, b in itertools.pairwise(cr) if is_water(a[2], a[3]))
        out["water"].append(
            {
                "no": k,
                "seconds_in_water": round(sec, 1),
                "speed_water": mean(wet),
                "speed_land": mean(dry),
                "speed_enter": round(abs(wet[0][5]), 1) if wet else None,
                "speed_water_max": round(max((abs(r[5]) for r in wet), default=0), 1),
                "speed_water_min": round(min((abs(r[5]) for r in wet), default=0), 1),
                "lowest_ground_m": round(min((T.height(r[2], r[3]) for r in wet), default=0), 1),
            }
        )
    return out


def show(s):
    print("\n===== 달리면서 꺾기")
    for r in s["turns"]:
        rad = "-" if r["radius_m"] is None else f"{r['radius_m']:5.1f} m"
        print(
            f"  W {r['ws_weight']:.1f} + {r['steer']} {r['steer_weight']:.1f} | 속도 {r['speed_in']:5.1f} -> {r['speed_turning']:5.1f} "
            f"(최저 {r['speed_min']:5.1f}) | 초당 {r['deg_per_s']:5.1f}° | 반경 {rad}"
        )
    print("===== 강 건너기")
    for r in s["water"]:
        print(
            f"  {r['no']}번 | 물속 {r['seconds_in_water']:5.1f}초 | 들어갈 때 {r['speed_enter']} | 물속 최저 {r['speed_water_min']} / 평균 {r['speed_water']} / 최고 {r['speed_water_max']}"
        )
    for m in s["skipped"]:
        print(f"  [건너뜀] {m}")


app = Flask(__name__)
R = Runner()


@app.route("/init", methods=["GET"])
def init():
    global R
    if R.file and not R.done:
        R.file.close()
    R = Runner()
    T = get_terrain()

    def y(x, z):
        return round(T.height(x, z) + 2.0, 2)

    print(
        f"[init] 시뮬레이터 연결됨. 측정 {len(R.steps)}단계, 6분 안팎\n[ 1/{len(R.steps)}] {R.step['name']}"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": SPAWN[0],
            "blStartY": y(*SPAWN),
            "blStartZ": SPAWN[1],
            "rdStartX": 20,
            "rdStartY": y(20, 285),
            "rdStartZ": 285,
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


@app.route("/info", methods=["POST"])
def info():
    d = request.get_json(force=True, silent=True) or {}
    if all(k in d for k in ("time", "playerPos", "playerBodyX", "playerSpeed")):
        R.on_info(d)
    return jsonify({"status": "success", "control": ""})


@app.route("/get_action", methods=["POST"])
def get_action():
    R.cmd = ws, ww, ad, aw = R.act()
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": ww},
            "moveAD": {"command": ad, "weight": aw},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@app.route("/<path:_any>", methods=["GET", "POST"])
def other(_any):
    return jsonify({"status": "success", "control": ""})


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    get_terrain()
    print(f"[M4-2 측정 주행] port {PORT}\n  시뮬레이터에서 Load Map -> m4_measure.map -> Start")
    app.run(host="0.0.0.0", port=PORT, threaded=False)
