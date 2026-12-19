# ============================================================
# 셀43-11: experiments/planning/m4/sim_stage5.py  (M4-4 우리 서버: ② 경로 주행 + 적 등장 + 발견 판정)
#  - 실행: python -m experiments.planning.m4.enemy_m4 A2   (창 1, 먼저)
#          python -m experiments.planning.m4.sim_stage5 A2 (창 2)
#    시뮬레이터: Load Map(m4_near_map.map) -> Start
#  - 순서: 대기 (적이 자리·포신 준비를 마칠 때까지) -> 접근 (우리 출발) -> 주행 (trigger_m 를 지나 적에게 출발 신호) -> Finish
#  - 적 위치는 두 곳에서만 읽음: 센서 역할의 sight.detect 와 기록. 주행(Follower)에는 안 들어감
#    발견 전까지 우리 쪽 판단이 적 위치를 모른다는 요구를 코드 구조로 지킴 (M4-5 도 detection 만 받음)
#  - M4-4 는 발견해도 안 피하고 Finish 까지 감
#  - 우리 위치·방향·속도는 /get_action 에서 읽음 (Pose). M4-3 처럼 /info 를 쓰면 안 됨
#    적 서버와 같이 돌리면 Versus 모드이고, Versus 모드의 /info 는 기본값으로 고정 (셀23-6 실측)
#    -> 첫 A5 실행: 차체 방향이 안 변하는 것으로 읽혀 Start 에서 끝없이 제자리 회전
#  - 결과: logs/M4/m4_4_<시나리오>_<시각>.json / .png
# ============================================================
import json
import logging
import math
import os
import sys
import time as wall
import urllib.request
from datetime import datetime

import numpy as np
from flask import Flask, jsonify, request

from experiments.planning.m4.measure_map import match, parse
from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import scenario as sn
from tank_autonomy.decide.planning.m4 import sight as si

PORT = int(os.environ.get("M4_PORT", 5000))  # noqa: PLW1508
ENEMY_URL = f"http://127.0.0.1:{os.environ.get('M4_ENEMY_PORT', 5100)}/state"  # noqa: PLW1508
ROUTE_NAME = "mid"
TIME_LIMIT = 240.0
OUT = ROOT / "logs" / "M4"
NAME = SC = START = ROUTE = BOXES = SIGHT = R = None
app = Flask(__name__)


def enemy_state():
    try:
        with urllib.request.urlopen(ENEMY_URL, timeout=0.3) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:  # noqa: BLE001
        return None


class Pose:
    """
    /get_action 의 position, turret -> 위치, 차체 방향, 속도
      차체 방향 = 포탑 각도 - rel + offset. rel = 우리가 포탑 명령으로 돌린 각 (명령 × 시간, 셀44-15: 포탑이 적을 주시하므로)
                 offset 은 0 에서 시작하고, 곧게 달리는 동안 '실제 움직인 방향'으로 맞춰 감
      속도: 위치 변화 / 지난 시간
    """

    def __init__(self):
        self.pos = self.heading = self.speed = None
        self.offset = 0.0
        self.view = self.gun_pitch = None  # 포탑(= 카메라) 방향, 포신 위아래
        self.rel = 0.0  # 포탑 - 차체 (°)
        self.turret_cmds = [0.0, 0.0]  # 포탑 좌우 명령 (부호 있는 세기): [앞 틱, 이번 틱]
        self.at = None
        self.prev = None  # (시각, 위치, 포탑 각도, rel)

    def update(self, data, now):
        try:
            pos = (float(data["position"]["x"]), float(data["position"]["z"]))
            tur = float(data["turret"]["x"]) % 360
            self.gun_pitch = float(data["turret"].get("y") or 0.0)
        except (KeyError, TypeError, ValueError):
            return False
        if self.at is not None:  # 지난 틱 동안 포탑이 차체에 대해 돈 각
            dt = min(now - self.at, 2.0)
            lag = min(dt, d.LAG_REAL)
            self.rel = d.adiff(
                self.rel + 40.0 * (self.turret_cmds[0] * lag + self.turret_cmds[1] * (dt - lag)),
                0.0,
            )
        self.at = now
        self.turret_cmds[0] = self.turret_cmds[1]
        if self.prev is None or math.dist(pos, self.prev[1]) > 30:
            self.speed, self.prev, self.rel, self.turret_cmds = (
                0.0,
                (now, pos, tur, 0.0),
                0.0,
                [0.0, 0.0],
            )
        elif now - self.prev[0] >= 0.2:
            t0, p0, tur0, rel0 = self.prev
            step = math.dist(pos, p0)
            self.speed = step / (now - t0)
            turn = d.adiff(tur - self.rel, tur0 - rel0)  # 차체가 돈 각
            if self.speed > 4 and abs(turn) < 8:
                err = d.adiff(d.bearing(p0, pos), tur0 - rel0 + turn / 2 + self.offset)
                if abs(err) < 40:
                    self.offset += 0.2 * err
            self.prev = (now, pos, tur, self.rel)
        self.pos, self.heading, self.view = pos, (tur - self.rel + self.offset) % 360, tur
        return True


class Run:
    def __init__(self):
        self.pose = Pose()
        self.f = d.Follower(ROUTE, BOXES)
        self.map_ok = False
        self.phase = "대기"
        self.t = self.t0 = self.pos = self.heading = self.speed = None
        self.visible = False  # 적이 우리를 볼 수 있나 (적 서버가 씀)
        self.in_camera = False  # 우리 카메라에 적 포탑이 보이나 (판단은 이때만)
        self.contact = False  # 적이 드러난 적이 있나 (이때부터 적이 조준)
        self.found = None  # 발견 순간의 기록
        self.prev = None  # 직전 틱의 (우리, 적)
        self.enemy = None  # 적 정답지 (센서·기록 전용)
        self.ours, self.theirs = [], []
        self.collisions = self.stops = 0
        self.collided = []  # 충돌마다 (시각, 자리, 시뮬레이터가 보낸 내용)
        self.moving = self.done = False
        self.last_hint = self.last_print = 0.0

    def hint(self, msg):
        if wall.time() - self.last_hint > 4:
            self.last_hint = wall.time()
            print(f"  {msg}", flush=True)

    def look(self, cmd):
        """포탑 명령 (좌우, 세기, 위아래, 세기). M4-4 는 포탑을 안 돌림"""
        return "", 0.0, "", 0.0

    def on_action(self, data):
        now = wall.time()
        if self.pose.update(data, now):
            self.t, self.pos, self.heading, self.speed = (
                now,
                self.pose.pos,
                self.pose.heading,
                self.pose.speed,
            )

    def sense(self, t, e):
        if not e or e.get("x") is None:
            return
        en = (float(e["x"]), float(e["z"]))
        self.enemy = e
        self.theirs.append(en)
        # 적이 다 드러나면 교전 시작: 그때부터 우리 화면 방향과 상관없이 적이 우리를 봄 (화면 밖이면 우리만 모르는 것 = 우리에게 불리하게)
        self.in_camera = SIGHT.detect(
            self.pos, self.heading if self.pose.view is None else self.pose.view, en
        )
        self.contact = self.contact or SIGHT.exposed(self.pos, en)
        self.visible = self.contact and SIGHT.mutual(self.pos, en)
        if self.in_camera and self.found is None:
            off = abs(d.adiff(d.bearing(self.pos, en), self.heading))
            self.found = {
                "t": round(t, 1),
                "us": [round(x, 1) for x in self.pos],
                "enemy": [round(x, 1) for x in en],
                "dist_m": round(math.dist(self.pos, en)),
                "off_deg": round(off),
                "progress": round(float(ROUTE.s[self.f.i] / ROUTE.length), 2),
                "hidden_by": SIGHT.why_hidden(*self.prev) if self.prev else "처음부터 보임",
                "before_signal": self.phase == "접근",
            }
            f = self.found
            print(
                f"\n  ★ [{t:5.1f}초] 적 발견! 거리 {f['dist_m']} m / 정면에서 {f['off_deg']}° / 경로 {f['progress']:.0%} "
                f"/ 직전까지 가리던 것: {f['hidden_by'] or '없음 (시야각 밖)'}\n",
                flush=True,
            )
        self.prev = (self.pos, en)

    def act(self):
        stop = ("STOP", 1.0, "", 0.0)
        if self.done:
            return stop
        if not self.map_ok:
            self.hint("맵 확인을 기다리는 중... (Load Map -> m4_near_map.map)")
            return stop
        if self.t is None or self.pos is None:
            self.hint("우리 위치를 기다리는 중... (/get_action 에 position, turret 이 안 옴)")
            return stop
        e = enemy_state()
        if self.phase == "대기":
            P = START
            if math.dist(self.pos, (P["x"], P["z"])) > 8:
                self.hint(
                    f"우리 전차가 Start 에 없음 ({self.pos[0]:.0f}, {self.pos[1]:.0f}) -> 시뮬레이터에서 Restart"
                )
                return stop
            if e is None:
                self.hint(
                    f"적 서버가 안 보임 -> 다른 창에서: python -m experiments.planning.m4.enemy_m4 {NAME}"
                )
                return stop
            if not e.get("ready"):
                self.hint(f"적이 준비하는 중... ({e.get('phase')})")
                return stop
            if e.get("x") is None or math.dist((e["x"], e["z"]), SC["spot"]) > 6:
                self.hint(
                    f"적이 시나리오 자리에 없음 -> 적 서버를 {NAME} 로 켰는지 확인하고 Restart"
                )
                return stop
            self.phase, self.t0 = "접근", self.t
            print("[출발] 적은 숨어서 대기 중", flush=True)
        t = self.t - self.t0
        cmd = self.f.step(self.pos, self.heading, self.speed)
        if self.phase == "접근" and ROUTE.s[self.f.i] >= SC["trigger_m"]:
            self.phase = "주행"
            print(f"  [{t:5.1f}초] 적에게 출발 신호", flush=True)
        self.sense(t, e)
        v = abs(self.speed)
        if self.f.phase == "drive":
            if self.moving and v < 1.0:
                self.stops += 1
                self.moving = False
            elif 5 < v < 40:
                self.moving = True
        self.ours.append(self.pos)
        if t - self.last_print >= 2.0:
            self.last_print = t
            seen = "발견함" if self.found else "적 안 보임"
            print(
                f"[{t:5.1f}초] {100 * ROUTE.s[self.f.i] / ROUTE.length:3.0f}% ({self.pos[0]:5.1f}, {self.pos[1]:5.1f}) 속도 {v:4.1f} / {seen}",
                flush=True,
            )
        if self.f.phase == "done":
            self.finish(t, True, "Finish 도착")
        elif t > TIME_LIMIT:
            self.finish(t, False, f"{TIME_LIMIT:.0f}초 안에 도착 못 함")
        return stop if self.done else cmd

    def finish(self, t, ok, why):
        self.done = True
        self.phase = "끝"
        e = self.enemy or {}
        shots = e.get("shots") or []
        yaw = e["t_yaw_aimed"] - e["t_seen"] if e.get("t_seen") and e.get("t_yaw_aimed") else None
        res = {
            "scenario": NAME,
            "kind": SC["kind"],
            "arrived": ok,
            "reason": why,
            "time_s": round(t, 1),
            "stops_midway": self.stops,
            "collisions": self.collisions,
            "detection": self.found,
            "enemy_yaw_aimed_s": None if yaw is None else round(yaw, 1),
            "enemy_could_fire_s": shots[0]["t_after_seen"] if shots else None,
        }
        OUT.mkdir(parents=True, exist_ok=True)
        base = OUT / f"m4_4_{NAME}_{datetime.now():%m%d_%H%M%S}"
        with open(f"{base}.json", "w", encoding="utf-8") as fp:
            json.dump(res, fp, ensure_ascii=False, indent=2)
        try:
            plot(res, self.ours, self.theirs, f"{base}.png")
        except Exception as ex:  # noqa: BLE001
            print(f"  (그림 저장 실패: {ex})")
        f = self.found
        print(f"\n===== {NAME}: {why} ({t:.1f}초) / 멈춤 {self.stops} / 충돌 {self.collisions}")
        if f:
            print(
                f"      발견: {f['t']}초, 거리 {f['dist_m']} m, 정면에서 {f['off_deg']}°, 가리던 것: {f['hidden_by'] or '없음'}"
            )
            print(
                f"      적 좌우 조준: {'기록 없음' if yaw is None else f'발견 후 {yaw:.1f}초'} / "
                f"적이 쏠 수 있게 됨: {'도착할 때까지 못 함' if not shots else '발견 후 ' + str(shots[0]['t_after_seen']) + '초'}"
            )
        else:
            print("      적을 발견하지 못함")
        print(f"[저장] {base}.json / .png\n  Ctrl+C 로 두 서버를 끄면 됩니다", flush=True)


def plot(res, ours, theirs, path):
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
    for c in d.load_places()["checkpoints"]:
        ax.add_patch(Ellipse((c["x"], c["z"]), c["w"], c["h"], fill=False, ec="red", lw=1.2))
    ax.plot(*ROUTE.pts.T, ls="--", color="#9ca3af", lw=1, label="계획 경로")
    ax.plot(*np.array(ours).T, color="#1d4ed8", lw=1.8, label="우리")
    if theirs:
        ax.plot(*np.array(theirs).T, color="#dc2626", lw=1.8, label="적")
    ax.plot(*SC["spot"], "o", mfc="white", mec="#dc2626", ms=8, label="적이 숨은 자리")
    f = res["detection"]
    if f:
        ax.plot(
            [f["us"][0], f["enemy"][0]],
            [f["us"][1], f["enemy"][1]],
            color="#dc2626",
            ls=":",
            lw=1.2,
        )
        ax.plot(*f["us"], "s", color="#1d4ed8", ms=8)
        ax.plot(*f["enemy"], "o", color="#dc2626", ms=8, label=f"발견 ({f['dist_m']} m)")
    ax.set(
        xlim=(0, 300),
        ylim=(0, 300),
        aspect="equal",
        title=f"M4-4 {res['scenario']}: {res['reason']} / {res['time_s']}초",
    )
    ax.legend(loc="lower left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


@app.route("/init", methods=["GET"])
def init():
    global R
    checked = R is not None and R.map_ok  # 상자는 Load Map 때 먼저 오고 /init 은 Start 때 옴
    R = Run()
    R.map_ok = checked
    T = get_terrain()

    def y(x, z):
        return round(T.height(x, z) + 2.0, 2)

    P = START
    (ex, ez) = SC["spot"]
    print(f"[init] M4-4 {NAME} / 우리 ({P['x']}, {P['z']}) / 적 ({ex}, {ez})", flush=True)
    return jsonify(
        {
            "startMode": "start",
            "blStartX": P["x"],
            "blStartY": y(P["x"], P["z"]),
            "blStartZ": P["z"],
            "rdStartX": ex,
            "rdStartY": y(ex, ez),
            "rdStartZ": ez,
            "trackingMode": True,
            "detectMode": SAVE_CAM,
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
        print(f"[맵 확인] 장애물 {len(boxes)}개, m4_near_map 맞음", flush=True)
    elif not ok and boxes:
        print(
            f"[맵이 다름] 시뮬레이터가 보낸 장애물 {len(boxes)}개 / M4 맵 {len(objs)}개 -> m4_near_map.map 을 열어 주세요",
            flush=True,
        )
    R.map_ok = ok
    return jsonify({"status": "success"})


@app.route("/info", methods=["POST"])
def info():
    """받기만 함: Versus 모드의 /info 는 기본값 고정"""
    return jsonify({"status": "success", "control": ""})


@app.route("/collision", methods=["POST"])
def collision():
    hit = request.get_json(force=True, silent=True)
    R.collisions += 1
    R.collided.append(
        {
            "t": None if R.t is None or R.t0 is None else round(R.t - R.t0, 1),
            "pos": R.pos,
            "data": hit,
        }
    )
    print(f"  [충돌!] {hit}", flush=True)
    return jsonify({"status": "success"})


@app.route("/get_action", methods=["POST"])
def get_action():
    R.on_action(request.get_json(force=True, silent=True) or {})
    ws, ww, ad, aw = cmd = R.act()
    qe, qw, rf, rw = R.look(cmd)
    R.pose.turret_cmds[1] = qw * {"E": 1, "Q": -1}.get(qe, 0)
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": ww},
            "moveAD": {"command": ad, "weight": aw},
            "turretQE": {"command": qe, "weight": qw},
            "turretRF": {"command": rf, "weight": rw},
            "fire": False,
        }
    )


@app.route("/state", methods=["GET"])
def state():
    """적 서버가 읽어 감: 출발 신호(phase '주행')와, 우리가 보이는지"""
    p = R.pos
    return jsonify(
        {
            "phase": R.phase,
            "visible": R.visible,
            "x": None if p is None else p[0],
            "z": None if p is None else p[1],
        }
    )


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


SAVE_CAM = False  # 카메라 사진 저장 (사용자 요청으로 꺼 둠. 다시 저장하려면 True)
CAM = {}  # 사진 저장 폴더 (판마다 하나)


@app.route("/detect", methods=["POST"])
def detect():
    """셀44-11: 시뮬레이터가 보내는 우리 카메라 사진 저장 (SAVE_CAM). 파일 이름에 그때 '보임' 판정을 적어 사진과 맞춰 봄"""
    f = next(iter(request.files.values()), None)
    if SAVE_CAM and f is not None and R.t0 is not None and not R.done:
        if CAM.get("run") is not R:
            CAM.update(run=R, dir=OUT / f"cam_{NAME}_{datetime.now():%m%d_%H%M%S}")
            CAM["dir"].mkdir(parents=True, exist_ok=True)
            print(f"  [카메라] 사진 저장: {CAM['dir']}", flush=True)
        f.save(
            CAM["dir"]
            / f"{R.t - R.t0:06.2f}_{'seen' if R.in_camera else 'no'}_{R.heading:.0f}deg.jpg"
        )
    return jsonify([])


@app.route("/<path:_any>", methods=["GET", "POST"])
def other(_any):
    return jsonify({"status": "success", "control": ""})


def setup(name):
    global NAME, SC, START, ROUTE, BOXES, SIGHT, R
    all_sc = sn.load_all()
    if name not in all_sc:
        sys.exit(f"시나리오 이름을 주세요: {' '.join(sorted(all_sc))}")
    NAME, SC, BOXES = name, all_sc[name], ob.load_boxes()[0]
    if "start" in SC:  # 셀45-1: 무작위 시작 (R) -> 거기서 Finish 까지 최단 경로
        START = {"x": SC["start"][0], "z": SC["start"][1]}
        ROUTE = d.make_route("short", start=tuple(SC["start"]), boxes=BOXES)
    else:
        START = d.load_places()["start"]
        ROUTE = d.make_route(ROUTE_NAME, boxes=BOXES)
    SIGHT = si.Sight()
    R = Run()


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    setup(sys.argv[1] if len(sys.argv) > 1 else "")
    print(
        f"[M4-4 우리 서버: {NAME}] port {PORT} / 경로 {ROUTE.length:.0f} m\n  시뮬레이터에서 Load Map -> m4_near_map.map -> Start"
    )
    app.run(host="0.0.0.0", port=PORT, threaded=True)
