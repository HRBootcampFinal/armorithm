# ============================================================
# roam_fight.py  (두 전차가 랜덤하게 돌아다니다가, 적이 보이면 우리 전차가 서서 예측 사격)
#  - 우리(파랑, 5000) = 쏘는 쪽 / 적(빨강, 5100) = 표적. 맵 = arena.map
#  - 주행: 랜덤 목적지까지 A* 길(장애물 회피) -> M4 Follower 로 따라감. 도착하거나 끼면 새 목적지
#  - 발견: 거리 ENGAGE 안 + 지형·장애물에 안 가림 + 포신이 닿음  -> 우리 전차 정지, 조준, 사격
#          LOST_SEC 동안 안 보이면 다시 돌아다님
#  - 적 위치는 적 /get_action 의 정답 값 (인식 오차 없음). 적은 쏘지 않고 돌아다니기만 함
#  - 실행: python roam_fight.py [seed]     기록: logs/M5/lead_roam_<시각>.csv
# ============================================================
import logging
import math
import random
import sys
import time
from datetime import datetime

from flask import Flask, jsonify, request

from nav import drive as d
from aim import lead
from nav import route as navi
from nav.pose import PoseM5
import shot_test as lt

ENGAGE = 125.0                 # 이 거리 안에서 보이면 교전 (m)
SPAWN_APART = 130.0            # 시작할 때 두 전차 사이 (m)
LOST_SEC = 2.0                 # 이만큼 안 보이면 교전 끝
OUR_CAP, ENEMY_CAP = 0.5, 0.35  # 최고 속도 (19.3 m/s 의 비율)
STUCK_SEC = 8.0                # 이만큼 거의 못 움직이면 새 길
NONE, STOP = lt.NONE, lt.STOP
lt.PATH = lt.LOGS / f"lead_roam_{datetime.now():%m%d_%H%M%S}.csv"


class Roamer:
    """전차 한 대의 랜덤 주행"""

    def __init__(self, boxes, rng, cap):
        self.B, self.rng, self.cap = boxes, rng, cap
        self.pose = PoseM5()
        self.halt()

    def halt(self):
        self.f, self.moved_at = None, None

    def free(self, p, gap=10.0):
        return all(30.0 <= v <= 270.0 for v in p) and all(
            math.hypot(max(o.x_min - p[0], 0, p[0] - o.x_max), max(o.z_min - p[1], 0, p[1] - o.z_max)) >= gap for o in self.B)

    def point(self, ok=lambda p: True):
        for _ in range(2000):
            p = (self.rng.uniform(30, 270), self.rng.uniform(30, 270))
            if self.free(p) and ok(p):
                return p
        raise RuntimeError("빈 자리를 못 찾음")

    def drive(self, now):
        """-> (moveWS, moveAD)"""
        pos, speed = self.pose.pos, self.pose.speed or 0.0
        if speed > 1.0 or self.moved_at is None:
            self.moved_at = now
        if self.f is None or self.f.phase == "done" or now - self.moved_at > STUCK_SEC:
            self.f, self.moved_at = None, now
            for gap in (7.0, 7.0, 5.0, 3.0, 1.5):           # 장애물 가까이에 선 경우: 여유를 줄여서 빠져나옴
                goal = self.point(lambda p: 50.0 <= math.dist(p, pos) <= 120.0)
                try:
                    route = navi.make_route(self.B, pos, goal, inflate=gap, round_clear=gap, speed_cap=self.cap)
                except ValueError:
                    continue
                self.f = d.Follower(route, self.B, finish=navi.finish_area(goal))
                break
            if self.f is None:
                return STOP, NONE
        ws, ww, ad, aw = self.f.step(pos, self.pose.heading, speed)
        return {"command": ws, "weight": ww}, {"command": ad, "weight": aw} if ad else NONE


class Fight(lt.Run):
    """lead_test.Run 의 표적 기록·결과 비교·csv 저장을 그대로 씀"""

    def reset(self):
        self.done += self.shots
        self.seed = self.fixed_seed if self.fixed_seed is not None else random.randrange(100000)
        rng = random.Random(self.seed)
        self.boxes = navi.boxes(lt.MAP)
        self.us = Roamer(self.boxes, rng, OUR_CAP)
        self.them = Roamer(self.boxes, random.Random(self.seed + 1), ENEMY_CAP)
        self.spot = self.us.point()                                             # 우리 시작 자리
        self.enemy_start = self.them.point(lambda p: math.dist(p, self.spot) >= SPAWN_APART)
        self.track = lt.deque(maxlen=200)
        self.tick, self.at = 0.6, None
        self.last_fire, self.fired, self.shots = -1e9, 0, []
        self.engaged, self.seen_at = False, -1e9

    def visible(self, me, en):
        """지형·장애물에 안 가리고 포신이 닿는가"""
        dist = math.dist(me, en)
        if not 5.0 < dist <= ENGAGE:
            return False
        a, b = (me[0], self.T.height(*me), me[1]), (en[0], self.T.height(*en), en[1])
        if lead.solve(self.sh, a, b, (0.0, 0.0), T=self.T) is None:
            return False
        y0, y1 = a[1] + self.sh.muzzle_h, b[1] + lead.TARGET_H
        for i in range(1, int(dist / 2)):
            k = i / (dist / 2)
            x, z = me[0] + (en[0] - me[0]) * k, me[1] + (en[1] - me[1]) * k
            if self.T.height(x, z) > y0 + (y1 - y0) * k - 0.3:
                return False
            if any(o.x_min <= x <= o.x_max and o.z_min <= z <= o.z_max for o in self.boxes):
                return False
        return True

    def target_step(self, data, now):
        if not self.them.pose.update(data, now):
            return STOP, NONE
        self.track.append((now, *self.them.pose.pos))
        self.check(now)
        return self.them.drive(now)

    def our_step(self, data, now):
        """-> (moveWS, moveAD, turretQE, turretRF, fire)"""
        p = self.us.pose
        if not p.update(data, now):
            return STOP, NONE, NONE, NONE, False
        if self.at is not None:
            self.tick = 0.8 * self.tick + 0.2 * min(now - self.at, 1.5)
        self.at = now
        track = self.recent(now, lt.TRACK_SEC)
        if len(track) >= 2 and self.visible(p.pos, track[-1][1:]):
            self.seen_at = now
            if not self.engaged:
                self.engaged = True
                self.us.halt()
        if self.engaged and now - self.seen_at > LOST_SEC:
            self.engaged = False
        if not self.engaged:
            move, turn = self.us.drive(now)
            p.turret_cmds[1] = 0.0
            return move, turn, NONE, NONE, False
        qe, rf, fire = self.shoot(track, now)
        p.turret_cmds[1] = qe["weight"] * {"E": 1, "Q": -1}.get(qe["command"], 0)     # 차체 방향 추정에 씀
        return STOP, NONE, qe, rf, fire

    def shoot(self, track, now):
        p = self.us.pose
        if len(track) < 2 or now - self.seen_at > 0 or self.fired >= lt.SHOTS:
            return NONE, NONE, False
        vel = lead.vel_from_track(track)
        t1, x1, z1 = track[-1]
        ex, ez = x1 + vel[0] * (now - t1), z1 + vel[1] * (now - t1)
        me = (p.pos[0], self.T.height(*p.pos), p.pos[1])
        enemy = (ex, self.T.height(ex, ez), ez)
        fire_at = lead.solve(self.sh, me, enemy, vel, lt.FIRE_LAG, self.T)
        aim = lead.solve(self.sh, me, enemy, vel, lt.FIRE_LAG + self.tick, self.T)
        if aim is None:
            return NONE, NONE, False
        speed = math.hypot(*vel)
        steady = speed < 1.0 or self.straight(track)          # 서 있거나 곧게 가는 중
        if ((p.speed or 0.0) < 0.3 and now - self.last_fire >= lt.RELOAD and steady
                and lead.ready(fire_at, p.view, p.gun_pitch, lt.HALF_W, lt.HALF_H)):
            self.fired += 1
            self.last_fire, self.spot = now, p.pos
            self.shots.append(dict(mode="roam", seed=self.seed, sx=round(p.pos[0], 1), sz=round(p.pos[1], 1), n=self.fired, t_fire=now,
                                   dist=round(fire_at.dist, 1), speed=round(speed, 2), flight=round(fire_at.t, 3),
                                   pred_x=round(fire_at.x, 2), pred_z=round(fire_at.z, 2)))
            print(f"[{self.fired}/{lt.SHOTS}] 발사: 거리 {fire_at.dist:.0f} m, 표적 {speed:.1f} m/s, 체공 {fire_at.t:.2f}초", flush=True)
            return NONE, NONE, True
        cmd = lead.turret_cmd(aim, p.view, p.gun_pitch, self.tick)
        return cmd["turretQE"], cmd["turretRF"], False


R = Fight()
player, enemy = Flask("roam_player"), Flask("roam_enemy")


def reply(move, turn, qe=NONE, rf=NONE, fire=False):
    return jsonify({"moveWS": move, "moveAD": turn, "turretQE": qe, "turretRF": rf, "fire": fire})


@player.route("/init", methods=["GET"])
def init():
    with lt.LOCK:
        R.reset()
    a, b = R.spot, R.enemy_start
    print(f"[init] seed {R.seed} / 쏘는 쪽 ({a[0]:.1f}, {a[1]:.1f}) / 표적 ({b[0]:.1f}, {b[1]:.1f}) / 거리 {math.dist(a, b):.0f} m", flush=True)
    return jsonify({
        "startMode": "start",
        "blStartX": round(a[0], 1), "blStartY": round(R.T.height(*a) + 1.5, 2), "blStartZ": round(a[1], 1),
        "rdStartX": round(b[0], 1), "rdStartY": round(R.T.height(*b) + 1.5, 2), "rdStartZ": round(b[1], 1),
        "trackingMode": True, "detectMode": False, "logMode": True,
        "stereoCameraMode": False, "enemyTracking": False,
        "saveSnapshot": False, "saveLog": False, "saveLidarData": False,
        "lux": 30000, "destoryObstaclesOnHit": False,
    })


@player.route("/get_action", methods=["POST"])
def our_action():
    data = request.get_json(force=True, silent=True) or {}
    with lt.LOCK:
        return reply(*R.our_step(data, time.time()))


@enemy.route("/get_action", methods=["POST"])
def enemy_action():
    data = request.get_json(force=True, silent=True) or {}
    with lt.LOCK:
        return reply(*R.target_step(data, time.time()))


@player.route("/update_bullet", methods=["POST"])
@enemy.route("/update_bullet", methods=["POST"])
def update_bullet():
    with lt.LOCK:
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


if __name__ == "__main__":
    if len(sys.argv) > 1:
        R.fixed_seed = int(sys.argv[1])
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    servers = [lt.serve(player, lt.PLAYER_PORT), lt.serve(enemy, lt.ENEMY_PORT)]
    print(f"[예측 사격 교전] 사격 서버 {lt.PLAYER_PORT}, 표적 서버 {lt.ENEMY_PORT} / 포탄 {R.sh.v:.1f} m/s / 기록 {lt.PATH.name}")
    print("  시뮬레이터: Mode = Versus -> Load Map(arena.map) -> Start")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for s in servers:
            s.shutdown()
