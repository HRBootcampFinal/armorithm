# ============================================================
# shot_test.py  (예측 조준 시험: aim/lead.py 를 시뮬레이터에서 확인)
#  - 배치 (arena.map): 우리(파랑, 5000) = 쏘는 쪽, 정지 / 적(빨강, 5100) = 표적, 두 점 사이 70 m 왕복
#      두 전차 자리는 판(/init)마다 랜덤. 거리 100 ~ 125 m (가운데 기준), 왕복 구간은 사격 방향에 수직
#      장애물·급경사를 피하고, 지형에 안 가려지며 포신이 닿는 배치만 씀 (random_layout)
#      쏘는 자리는 표적 구간보다 HILL m 이상 높은 언덕 위
#  - wild 모드: 표적이 랜덤하게 꺾고 서고, 발사 후에도 계속 움직임. 쏘는 쪽은 관측한 움직임만 씀
#      python shot_test.py wild [seed]
#      seed 를 주면 같은 배치를 다시 만듦: python shot_test.py <seed>
#  - 표적은 직진 중일 때만 맞고, 포탄이 날아가는 동안은 핸들을 안 꺾음 (lead.py 의 '등속 직진' 가정을 지킨 시험)
#  - 쏘는 쪽은 표적의 /get_action 자리(정답 위치)로 속도를 구함 (예측 계산만 확인, 인식 오차 없음)
#  - 기록: logs/M5/lead_test_<시각>.csv
#      pred_err = 예측 지점과 (발사 + 체공시간) 때 표적 실제 자리의 거리 (m)
#      side     = 떨어진 자리가 그때 표적에서 좌우로 벗어난 거리 (m, + = 오른쪽)
#  - 실행: python shot_test.py
#          시뮬레이터: Mode = Versus -> Load Map(arena.map) -> Start
#  - 끝나면 Ctrl+C
# ============================================================
import csv
import json
import logging
import math
import random
import socket
import sys
import threading
import time
from collections import deque
from datetime import datetime

from flask import Flask, jsonify, request
from werkzeug.serving import make_server

from aim.terrain import ROOT, get_terrain
from aim import ballistics, lead

PLAYER_PORT, ENEMY_PORT = 5000, 5100     # 5000(파랑) = 쏘는 쪽, 5100(빨강) = 표적
MAP = ROOT / "data" / "arena.map"
DIST = (100.0, 125.0)                  # 쏘는 쪽 <-> 왕복 구간 가운데 (m)
MIN_FIRE = 100.0                       # 이보다 가까우면 안 쏨 (m)
HALF_LINE = 35.0                       # 왕복 구간 절반 길이 (m)
HILL = 10.0                            # 쏘는 자리가 표적 구간의 가장 높은 곳보다 이만큼 이상 높음 (m)
EDGE = 25.0                            # 맵 가장자리에서 띄움 (m)
ARRIVE = 8.0                           # 끝점에서 이 안이면 반대쪽으로 (m)
GAS = 0.35                             # 표적 전진 세기
SHOTS = 15
RELOAD = 6.5                           # 발사 간격 (초)
FIRE_LAG = 0.0                         # 발사 명령 -> 포탄이 나가기까지 (초). M5-1 실측에서 약 0
TRACK_SEC = 1.3                        # 속도를 구할 때 쓰는 기록 길이 (초)
STRAIGHT_DEG = 8.0                     # 진행 방향이 이보다 덜 바뀌었을 때만 쏨 (°)
HALF_W, HALF_H = 1.5, 0.8              # 발사 허용 오차 (m)

LOGS = ROOT / "logs"
LOGS.mkdir(parents=True, exist_ok=True)
PATH = LOGS / f"lead_test_{datetime.now():%m%d_%H%M%S}.csv"
HIT_R = 2.0                            # 예측 오차가 이 안이면 '맞을 만함' 으로 셈 (m, 대략값)
COLS = ["mode", "seed", "sx", "sz", "n", "t_fire", "dist", "speed", "flight", "pred_x", "pred_z", "real_x", "real_z", "pred_err",
        "result", "ix", "iy", "iz", "side"]
STOP = {"command": "STOP", "weight": 1.0}
NONE = {"command": "", "weight": 0.0}
LOCK = threading.Lock()


def random_layout(T, sh, seed):
    """seed -> (쏘는 자리, 표적 점 A, 표적 점 B)"""
    rng = random.Random(seed)
    boxes = [(o["position"]["x"], o["position"]["z"]) for o in json.loads(MAP.read_text(encoding="utf-8"))["obstacles"]]
    inside = lambda p: all(EDGE <= v <= 300 - EDGE for v in p)
    clear = lambda p, r: all(math.dist(p, o) >= r for o in boxes)
    mix = lambda p, q, k: (p[0] + (q[0] - p[0]) * k, p[1] + (q[1] - p[1]) * k)

    def usable(s, t):
        """s 에서 t 가 지형·장애물에 안 가려지고 포신이 닿는가"""
        me, en = (s[0], T.height(*s), s[1]), (t[0], T.height(*t), t[1])
        if lead.solve(sh, me, en, (0.0, 0.0), T=T) is None:
            return False
        y0, y1 = me[1] + sh.muzzle_h, en[1] + lead.TARGET_H
        for i in range(1, 30):
            q = mix(s, t, i / 30)
            if T.height(*q) > y0 + (y1 - y0) * i / 30 - 0.3 or not clear(q, 8.0):
                return False
        return True

    for _ in range(200000):
        s = (rng.uniform(EDGE, 300 - EDGE), rng.uniform(EDGE, 300 - EDGE))
        az, d = rng.uniform(0, 2 * math.pi), rng.uniform(*DIST)
        c = (s[0] + d * math.sin(az), s[1] + d * math.cos(az))
        ux, uz = math.cos(az), -math.sin(az)                      # 사격 방향에 수직
        a, b = (c[0] - HALF_LINE * ux, c[1] - HALF_LINE * uz), (c[0] + HALF_LINE * ux, c[1] + HALF_LINE * uz)
        line = [mix(a, b, i / 10) for i in range(11)]
        if not (inside(a) and inside(b) and clear(s, 15.0) and all(clear(p, 18.0) for p in line)):
            continue
        hs = [T.height(*p) for p in line]
        if T.height(*s) - max(hs) < HILL:                        # 언덕 위에서 내려다보는 배치만
            continue
        if max(abs(T.slope_along(*s, k)) for k in range(0, 180, 30)) > 8.0:   # 전차가 설 자리는 너무 기울지 않게
            continue
        if max(abs(q - p) for p, q in zip(hs, hs[1:])) > 1.2:    # 7 m 에 1.2 m 넘게 오르내리면 버림
            continue
        if all(usable(s, p) for p in line):
            return tuple(round(v, 1) for v in s), tuple(round(v, 1) for v in a), tuple(round(v, 1) for v in b)
    raise RuntimeError(f"배치를 못 만듦 (seed {seed})")


class Run:
    def __init__(self):
        self.T, self.sh = get_terrain(), ballistics.load()
        self.shots = []                    # 판이 바뀌어도 지난 기록은 csv 에 남김
        self.done = []
        self.fixed_seed = None
        self.wild = False
        self.reset()

    def reset(self):
        self.done += self.shots
        self.seed = self.fixed_seed if self.fixed_seed is not None else random.randrange(100000)
        self.spot, self.a, self.b = random_layout(self.T, self.sh, self.seed)
        self.rng = random.Random(self.seed)
        self.act, self.act_until = ("go", 0.0), 0.0     # wild 모드의 지금 동작 (종류, 핸들 세기)
        self.track = deque(maxlen=200)     # 표적 (시각, x, z)
        self.goal = self.b
        self.turned_at = 0.0               # 표적이 마지막으로 핸들을 꺾은 시각
        self.hold_until = 0.0              # 이때까지는 핸들을 안 꺾음 (포탄이 날아가는 동안 등속 직진)
        self.tick = 0.6
        self.at = None
        self.last_fire = -1e9
        self.fired = 0
        self.shots = []                    # 발사한 포탄 (결과를 채워 넣음)

    # ---------------- 표적 (파랑) ----------------
    def target(self, pos, now):
        self.track.append((now, pos[0], pos[1]))
        if math.dist(pos, self.goal) < ARRIVE:
            self.goal = self.a if self.goal == self.b else self.b
        old = next((p for p in reversed(self.track) if math.dist(pos, p[1:]) > 1.0), None)
        move, turn = {"command": "W", "weight": GAS}, NONE
        if old is not None and now >= self.hold_until:
            course = math.degrees(math.atan2(pos[0] - old[1], pos[1] - old[2]))
            err = lead.adiff(math.degrees(math.atan2(self.goal[0] - pos[0], self.goal[1] - pos[1])), course)
            if abs(err) > 3.0:
                turn = {"command": "D" if err > 0 else "A", "weight": round(min(1.0, abs(err) / 50.0), 3)}
                self.turned_at = now
        return self.maneuver(pos, now, move, turn) if self.wild else (move, turn)

    def maneuver(self, pos, now, move, turn):
        """wild 모드: 직진 / 꺾기 / 서기를 랜덤한 시간 동안. 구간에서 너무 벗어나면 끝점 쪽으로 되돌아옴"""
        center = ((self.a[0] + self.b[0]) / 2, (self.a[1] + self.b[1]) / 2)
        if math.dist(pos, center) > HALF_LINE:
            return move, turn
        if now >= self.act_until:
            k = self.rng.random()
            if k < 0.5:
                self.act, sec = ("go", 0.0), self.rng.uniform(1.5, 4.0)
            elif k < 0.8:
                self.act, sec = ("turn", self.rng.choice((-1, 1)) * self.rng.uniform(0.4, 1.0)), self.rng.uniform(0.8, 2.0)
            else:
                self.act, sec = ("stop", 0.0), self.rng.uniform(1.0, 2.5)
            self.act_until = now + sec
        kind, w = self.act
        if kind == "stop":
            return STOP, NONE
        if kind == "turn":
            return move, {"command": "D" if w > 0 else "A", "weight": round(abs(w), 3)}
        return move, NONE

    def recent(self, now, sec):
        return [p for p in self.track if now - p[0] <= sec]

    def at_time(self, t):
        """표적 기록에서 시각 t 의 자리 (사이 값은 직선 보간). 아직 없으면 None"""
        for p, q in zip(self.track, list(self.track)[1:]):
            if p[0] <= t <= q[0]:
                k = (t - p[0]) / max(q[0] - p[0], 1e-6)
                return p[1] + (q[1] - p[1]) * k, p[2] + (q[2] - p[2]) * k
        return None

    def straight(self, track):
        """기록 앞 절반과 뒤 절반의 진행 방향 차이가 작은가"""
        if len(track) < 3:
            return False
        m = track[len(track) // 2]
        h = [math.degrees(math.atan2(q[1] - p[1], q[2] - p[2])) for p, q in ((track[0], m), (m, track[-1]))]
        return abs(lead.adiff(h[1], h[0])) <= STRAIGHT_DEG

    # ---------------- 쏘는 쪽 (빨강) ----------------
    def shooter(self, pos, yaw, pitch, now):
        if self.at is not None:
            self.tick = 0.8 * self.tick + 0.2 * min(now - self.at, 1.5)
        self.at = now
        track = self.recent(now, TRACK_SEC)
        if len(track) < 2 or self.fired >= SHOTS:
            return NONE, NONE, False
        vel = lead.vel_from_track(track)
        t1, x1, z1 = track[-1]
        ex, ez = x1 + vel[0] * (now - t1), z1 + vel[1] * (now - t1)      # 지금 표적 자리
        me = (pos[0], self.T.height(*pos), pos[1])
        enemy = (ex, self.T.height(ex, ez), ez)
        fire_at = lead.solve(self.sh, me, enemy, vel, FIRE_LAG, self.T)             # 지금 쏘면 맞는 각
        aim = lead.solve(self.sh, me, enemy, vel, FIRE_LAG + self.tick, self.T)     # 다음 틱에 맞는 각 (포탑을 미리 돌림)
        if aim is None:
            return NONE, NONE, False
        speed = math.hypot(*vel)
        left = math.dist((ex, ez), self.goal) - ARRIVE          # 표적이 돌기 시작하는 곳까지 남은 거리
        if (now - self.last_fire >= RELOAD and speed > 2.0 and self.straight(track) and (self.wild or now - self.turned_at > TRACK_SEC)
                and fire_at is not None and fire_at.dist >= MIN_FIRE and (self.wild or left > speed * (fire_at.t + 0.5))    # 포탄이 가는 동안 안 꺾는 구간에서만
                and lead.ready(fire_at, yaw, pitch, HALF_W, HALF_H)):
            self.fired += 1
            self.last_fire = now
            self.hold_until = 0.0 if self.wild else now + fire_at.t + 0.8
            self.shots.append(dict(mode="wild" if self.wild else "straight", seed=self.seed, sx=self.spot[0], sz=self.spot[1], n=self.fired, t_fire=now, dist=round(fire_at.dist, 1), speed=round(speed, 2),
                                   flight=round(fire_at.t, 3), pred_x=round(fire_at.x, 2), pred_z=round(fire_at.z, 2)))
            print(f"[{self.fired}/{SHOTS}] 발사: 거리 {fire_at.dist:.0f} m, 표적 {speed:.1f} m/s, 체공 {fire_at.t:.2f}초")
            return NONE, NONE, True
        cmd = lead.turret_cmd(aim, yaw, pitch, self.tick)
        return cmd["turretQE"], cmd["turretRF"], False

    # ---------------- 결과 ----------------
    def check(self, now):
        """체공시간이 지난 발: 그때 표적이 실제로 있던 자리와 비교"""
        for s in self.shots:
            if "pred_err" in s:
                continue
            real = self.at_time(s["t_fire"] + FIRE_LAG + s["flight"])
            if real is None:
                continue
            s["real_x"], s["real_z"] = round(real[0], 2), round(real[1], 2)
            s["pred_err"] = round(math.dist(real, (s["pred_x"], s["pred_z"])), 2)
            print(f"  [{s['n']}] 예측 오차 {s['pred_err']:.2f} m")
            self.side(s)
            self.save()

    def side(self, s):
        """떨어진 자리와 그때 표적의 좌우 차이 (결과와 표적 자리가 둘 다 있을 때)"""
        if "ix" not in s or "real_x" not in s:
            return
        sx, sz = self.spot
        diff = lead.adiff(math.degrees(math.atan2(s["ix"] - sx, s["iz"] - sz)),
                          math.degrees(math.atan2(s["real_x"] - sx, s["real_z"] - sz)))
        s["side"] = round(math.dist(self.spot, (s["real_x"], s["real_z"])) * math.tan(math.radians(diff)), 2)
        print(f"  [{s['n']}] {s['result']} / 좌우 {s['side']:+.2f} m")

    def bullet(self, data):
        if data != getattr(self, "last_bullet", None):      # 두 서버가 같은 포탄을 각각 알려 줌 -> 한 번만 찍음
            print(f"[포탄] {data}", flush=True)
        self.last_bullet = data
        s = self.shots[-1] if self.shots else None        # 발사 간격이 6.5초라 가장 최근 발의 결과
        if s is None or "result" in s or not isinstance(data, dict):
            return
        s["result"] = data.get("hit")
        try:
            s["ix"], s["iy"], s["iz"] = float(data["x"]), float(data["y"]), float(data["z"])
        except (KeyError, TypeError, ValueError):
            pass
        self.side(s)
        self.save()

    def save(self):
        with open(PATH, "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.DictWriter(fp, COLS, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.done + self.shots)


R = Run()
player, enemy = Flask("lead_player"), Flask("lead_enemy")


def idle():
    return jsonify({"moveWS": STOP, "moveAD": NONE, "turretQE": NONE, "turretRF": NONE, "fire": False})


@player.route("/init", methods=["GET"])
def init():
    with LOCK:
        R.reset()
    A, B, SHOOTER = R.a, R.b, R.spot
    print(f"[init] seed {R.seed} / 쏘는 쪽 {SHOOTER} / 표적 {A} <-> {B} / 거리 {math.dist(SHOOTER, A):.0f} m (끝점)")
    return jsonify({
        "startMode": "start",
        "blStartX": SHOOTER[0], "blStartY": round(R.T.height(*SHOOTER) + 1.5, 2), "blStartZ": SHOOTER[1],
        "rdStartX": A[0], "rdStartY": round(R.T.height(*A) + 1.5, 2), "rdStartZ": A[1],
        "trackingMode": True, "detectMode": False, "logMode": True,
        "stereoCameraMode": False, "enemyTracking": False,
        "saveSnapshot": False, "saveLog": False, "saveLidarData": False,
        "lux": 30000, "destoryObstaclesOnHit": False,
    })


@enemy.route("/get_action", methods=["POST"])
def target_action():
    d = request.get_json(force=True, silent=True) or {}
    try:
        pos = (float(d["position"]["x"]), float(d["position"]["z"]))
    except (KeyError, TypeError, ValueError):
        return idle()
    with LOCK:
        now = time.time()
        move, turn = R.target(pos, now)
        R.check(now)
    return jsonify({"moveWS": move, "moveAD": turn, "turretQE": NONE, "turretRF": NONE, "fire": False})


@player.route("/get_action", methods=["POST"])
def shooter_action():
    d = request.get_json(force=True, silent=True) or {}
    try:
        pos = (float(d["position"]["x"]), float(d["position"]["z"]))
        yaw, pitch = float(d["turret"]["x"]) % 360, float(d["turret"].get("y") or 0.0)
    except (KeyError, TypeError, ValueError):
        return idle()
    with LOCK:
        qe, rf, fire = R.shooter(pos, yaw, pitch, time.time())
    return jsonify({"moveWS": STOP, "moveAD": NONE, "turretQE": qe, "turretRF": rf, "fire": fire})


@player.route("/update_bullet", methods=["POST"])
@enemy.route("/update_bullet", methods=["POST"])
def update_bullet():
    with LOCK:
        R.bullet(request.get_json(force=True, silent=True))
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
    """다른 서버가 이미 쓰는 포트면 시작하지 않음 (Windows 는 겹쳐 열려서 시뮬레이터가 엉뚱한 서버에 붙음)"""
    with socket.socket() as probe:
        probe.settimeout(0.5)
        if probe.connect_ex(("127.0.0.1", port)) == 0:
            sys.exit(f"[중단] {port}번 포트를 이미 다른 서버가 쓰고 있음. 그 터미널에서 Ctrl+C 로 끈 뒤 다시 실행")
    s = make_server("0.0.0.0", port, app, threaded=True)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    return s


if __name__ == "__main__":
    args = sys.argv[1:]
    R.wild = "wild" in args
    seeds = [int(a) for a in args if a != "wild"]
    if seeds:
        R.fixed_seed = seeds[0]
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    servers = [serve(player, PLAYER_PORT), serve(enemy, ENEMY_PORT)]
    print(f"[예측 사격 시험] 사격 서버 {PLAYER_PORT}, 표적 서버 {ENEMY_PORT} / 포탄 {R.sh.v:.1f} m/s / 기록 {PATH.name}")
    print("  시뮬레이터: Mode = Versus -> Load Map(arena.map) -> Start")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for s in servers:
            s.shutdown()
