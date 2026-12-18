# ============================================================
# 셀43-7: experiments/planning/m4/sim_stage4.py  (M4-3 시뮬레이터 주행: 적 없이 Start -> Finish)
#  - 실행: python -m experiments.planning.m4.sim_stage4          최단 경로
#          python -m experiments.planning.m4.sim_stage4 mid      장애물 밭 가운데로 지나는 경로
#  - 시뮬레이터: Load Map(m4_near_map.map) -> Start
#  - 차체 방향·속도·시각은 /info 값을 그대로 씀 (M3처럼 위치 변화로 추정하지 않음)
#  - 시뮬레이터가 보낸 장애물 상자가 M4 맵 79개와 안 맞으면 출발하지 않음
#    (M4-2 측정 때 어떤 맵이 열려 있었는지 나중에 알 수 없었음 -> 잘못 연 채로 달리는 걸 막음)
#  - 맵 확인 결과는 /init 을 지나도 유지: 상자는 Load Map 때 먼저 오고 /init 은 Start 때 옴
#    (첫 실행에서 /init 이 확인 결과를 지워서 전차가 출발하지 못했음)
#  - 결과: logs/M4/m4_3_<경로>_<시각>.csv / .json / .png (계획 경로와 실제 경로)
# ============================================================
import csv
import json
import logging
import sys
import time as wall
from datetime import datetime

import numpy as np
from flask import Flask, jsonify, request

from experiments.planning.m4.measure_map import match, parse
from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob

PORT = 5000
RED = (12.0, 12.0)  # 이번 단계는 적이 없음: 경로에서 먼 구석에 세워 둠
TIME_LIMIT = 240.0
OUT = ROOT / "logs" / "M4"
NAME = "short"
ROUTE = None
BOXES = None
app = Flask(__name__)


class Run:
    def __init__(self):
        self.f = d.Follower(ROUTE, BOXES)
        self.map_ok = False
        self.t = self.t0 = None
        self.pos = self.heading = self.speed = None
        self.cmd = ("STOP", 1.0, "", 0.0)
        self.rows, self.collisions = [], 0
        self.done = False
        self.stops, self.moving = 0, False
        self.last_hint = self.last_print = 0.0

    def hint(self, msg):
        if wall.time() - self.last_hint > 4:
            self.last_hint = wall.time()
            print(f"  {msg}")

    def on_info(self, data):
        p = data["playerPos"]
        self.t = float(data["time"])
        self.pos = (float(p["x"]), float(p["z"]))
        self.heading = float(data["playerBodyX"]) % 360
        self.speed = float(data["playerSpeed"])

    def act(self):
        stop = ("STOP", 1.0, "", 0.0)
        if self.done:
            return stop
        if not self.map_ok:
            self.hint("맵 확인을 기다리는 중... (Load Map -> m4_near_map.map 인지 확인)")
            return stop
        if self.t is None:
            self.hint("/info 를 기다리는 중...")
            return stop
        if self.t0 is None:
            self.t0 = self.t
            print("[출발]")
        cmd = self.f.step(self.pos, self.heading, self.speed)
        t, v = self.t - self.t0, abs(self.speed)
        if self.f.phase == "drive":
            if self.moving and v < 1.0:
                self.stops += 1
                self.moving = False
                print(f"  [멈춤] {t:5.1f}초 ({self.pos[0]:.0f}, {self.pos[1]:.0f})")
            elif 5 < v < 40:
                self.moving = True
        self.rows.append(
            [
                round(t, 2),
                self.f.phase,
                round(self.pos[0], 2),
                round(self.pos[1], 2),
                round(self.heading, 1),
                round(self.speed, 2),
                *cmd,
            ]
        )
        if t - self.last_print >= 2.0:
            self.last_print = t
            prog = 100 * ROUTE.s[self.f.i] / ROUTE.length
            print(
                f"[{t:5.1f}초] {prog:3.0f}% ({self.pos[0]:5.1f}, {self.pos[1]:5.1f}) 속도 {v:4.1f} / {cmd[0]} {cmd[2]} {cmd[3] if cmd[2] else ''}"
            )
        if self.f.phase == "done":
            self.finish(True, "Finish 도착")
        elif t > TIME_LIMIT:
            self.finish(False, f"{TIME_LIMIT:.0f}초 안에 도착 못 함")
        return stop if self.done else cmd

    def finish(self, ok, why):
        self.done = True
        xy = np.array([[r[2], r[3]] for r in self.rows])
        dev = float(max(np.hypot(ROUTE.pts[:, 0] - x, ROUTE.pts[:, 1] - z).min() for x, z in xy))
        res = {
            "route": NAME,
            "success": ok,
            "reason": why,
            "time_s": self.rows[-1][0],
            "length_m": round(ROUTE.length),
            "stops_midway": self.stops,
            "guard_stops": self.f.guard_stops,
            "collisions": self.collisions,
            "max_deviation_m": round(dev, 1),
            "max_speed": round(
                max((abs(r[5]) for r in self.rows if abs(r[5]) < d.V_MAX * 1.2), default=0.0), 1
            ),
        }
        OUT.mkdir(parents=True, exist_ok=True)
        base = OUT / f"m4_3_{NAME}_{datetime.now():%m%d_%H%M%S}"
        with open(f"{base}.csv", "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.writer(fp)
            w.writerow(["t", "phase", "x", "z", "heading", "speed", "ws", "ws_w", "ad", "ad_w"])
            w.writerows(self.rows)
        with open(f"{base}.json", "w", encoding="utf-8") as fp:
            json.dump(res, fp, ensure_ascii=False, indent=2)
        try:
            plot(xy, res, f"{base}.png")
        except Exception as ex:  # noqa: BLE001
            print(f"  (그림 저장 실패: {ex})")
        print(f"\n===== {'성공' if ok else '실패'}: {why}")
        print(
            f"      시간 {res['time_s']:.1f}초 / 경로 {res['length_m']} m / 최고 속도 {res['max_speed']} m/s"
        )
        print(
            f"      중간에 멈춘 횟수 {self.stops} / 충돌 {self.collisions}회 / 경로에서 최대 {dev:.1f} m 벗어남"
        )
        print(f"[저장] {base}.csv / .json / .png\n  Ctrl+C 로 끄면 됩니다")


def plot(xy, res, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse, Rectangle

    plt.rcParams["font.family"] = "Malgun Gothic"
    fig, ax = plt.subplots(figsize=(8, 8), dpi=100)
    for o in BOXES:
        ax.add_patch(
            Rectangle((o.x_min, o.z_min), o.x_max - o.x_min, o.z_max - o.z_min, color="#6b7280")
        )
    P = d.load_places()
    for c in P["checkpoints"]:
        ax.add_patch(Ellipse((c["x"], c["z"]), c["w"], c["h"], fill=False, ec="red", lw=1.5))
    for k in ("start", "finish"):
        ax.add_patch(
            Ellipse((P[k]["x"], P[k]["z"]), P[k]["w"], P[k]["h"], fill=False, ec="#1d4ed8", lw=1.5)
        )
    ax.plot(*ROUTE.pts.T, ls="--", color="#1d4ed8", lw=1, label="계획 경로")
    ax.plot(*xy.T, color="#dc2626", lw=1.8, label="실제 주행")
    ax.set(
        xlim=(0, 300),
        ylim=(0, 300),
        aspect="equal",
        title=f"M4-3 {NAME}: {res['reason']} / {res['time_s']:.1f}초 / 멈춤 {res['stops_midway']} / 충돌 {res['collisions']}",
    )
    ax.legend(loc="lower left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


R = None


@app.route("/init", methods=["GET"])
def init():
    global R
    checked = R is not None and R.map_ok
    R = Run()
    R.map_ok = checked
    T = get_terrain()

    def y(x, z):
        return round(T.height(x, z) + 2.0, 2)

    P = d.load_places()["start"]
    print(f"[init] M4-3 '{NAME}' 경로 {ROUTE.length:.0f} m")
    return jsonify(
        {
            "startMode": "start",
            "blStartX": P["x"],
            "blStartY": y(P["x"], P["z"]),
            "blStartZ": P["z"],
            "rdStartX": RED[0],
            "rdStartY": y(*RED),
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


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    boxes = parse(request.get_json(force=True, silent=True) or {})
    objs = ob.load_objects()
    _, missing = match(boxes, objs)
    ok = len(boxes) == len(objs) and not missing
    if ok and not R.map_ok:
        print(f"[맵 확인] 장애물 {len(boxes)}개, m4_near_map 맞음")
    elif not ok:
        print(
            f"[맵이 다름] 시뮬레이터가 보낸 장애물 {len(boxes)}개 / M4 맵 {len(objs)}개 -> Load Map 에서 m4_near_map.map 을 열어 주세요"
        )
    R.map_ok = ok
    return jsonify({"status": "success"})


@app.route("/info", methods=["POST"])
def info():
    data = request.get_json(force=True, silent=True) or {}
    if all(k in data for k in ("time", "playerPos", "playerBodyX", "playerSpeed")):
        R.on_info(data)
    return jsonify({"status": "success", "control": ""})


@app.route("/collision", methods=["POST"])
def collision():
    R.collisions += 1
    print(f"  [충돌!] {request.get_json(force=True, silent=True)}")
    return jsonify({"status": "success"})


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


def setup(name):
    global NAME, ROUTE, BOXES, R
    if name not in d.ROUTES:
        sys.exit(f"경로 이름은 {list(d.ROUTES)} 중 하나")
    NAME, BOXES = name, ob.load_boxes()[0]
    ROUTE = d.make_route(name, boxes=BOXES)
    R = Run()


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    get_terrain()
    setup(sys.argv[1] if len(sys.argv) > 1 else "short")
    print(
        f"[M4-3 주행: {NAME}] port {PORT} / 경로 {ROUTE.length:.0f} m\n  시뮬레이터에서 Load Map -> m4_near_map.map -> Start"
    )
    app.run(host="0.0.0.0", port=PORT, threaded=False)
