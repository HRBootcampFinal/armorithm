"""시뮬레이터 없이 Versus 주행까지 시험하는 간이 시뮬레이터. 양쪽 서버의 조종 명령대로 전차 두 대를 움직인다.

  python scripts/play_fake_versus.py --player-port 5000 --enemy-port 5100 --seconds 75
실제 Versus처럼 /info의 위치·차체·포탑은 처음 값에 멈춰 있고 실제 값은 /get_action에만 넣는다.
속도 19.44 m/s·가속 2.4 m/s²·회전 40°/s (모두 weight 1당, 실측). 지형 경사와 미끄러짐은 없다.
"""
import argparse
import json
import math
import os
import sys
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SIGN = {"D": 1, "A": -1, "E": 1, "Q": -1}


class Tank:
    def __init__(self, x, z, h, boxes, radius=2.0):
        self.x, self.z, self.h, self.tur, self.v = x, z, h, h, 0.0
        self.boxes, self.r, self.cmd = boxes, radius, {}
        self.path_m, self.trail = 0.0, [(x, z)]

    def step(self, dt):
        g = lambda k: ((self.cmd.get(k) or {}).get("command") or "", float((self.cmd.get(k) or {}).get("weight") or 0))  # noqa: E731
        ws, w = g("moveWS")
        goal = {"W": 19.44 * w, "S": -8.3 * w}.get(ws, 0.0)
        a = 2.4 * max(w, 0.2) if ws in ("W", "S") else 20.0
        self.v += max(-a * dt, min(a * dt, goal - self.v))
        ad, q = g("moveAD"), g("turretQE")
        turn = SIGN.get(ad[0], 0) * ad[1] * 40.0 * dt
        self.h = (self.h + turn) % 360.0
        self.tur = (self.tur + turn + SIGN.get(q[0], 0) * q[1] * 40.0 * dt) % 360.0
        nx, nz = self.x + self.v * math.sin(math.radians(self.h)) * dt, self.z + self.v * math.cos(math.radians(self.h)) * dt
        gap = lambda x, z: min(math.hypot(max(b[0] - x, 0, x - b[1]), max(b[2] - z, 0, z - b[3])) for b in self.boxes)  # noqa: E731
        if not (1 < nx < 299 and 1 < nz < 299) or (gap(nx, nz) < self.r and gap(nx, nz) <= gap(self.x, self.z)):
            self.v = 0.0
            return
        self.path_m += math.hypot(nx - self.x, nz - self.z)
        self.x, self.z = nx, nz
        self.trail.append((nx, nz))

    def action(self):
        return {"position": {"x": round(self.x, 2), "y": 9.0, "z": round(self.z, 2)}, "turret": {"x": round(self.tur, 2), "y": 0.0}}


def main():
    from play_recorded_sim import call, info
    from risk_map import config
    from risk_map.context import load_obstacle_boxes
    ap = argparse.ArgumentParser()
    ap.add_argument("--player-port", type=int, default=5000)
    ap.add_argument("--enemy-port", type=int, default=5100)
    ap.add_argument("--seconds", type=float, default=75.0)
    ap.add_argument("--mid", action="store_true", help="진행 중인 시뮬레이터에 붙는 경우: /init 없이 시작, 적 차체는 /info의 180도와 다름")
    ap.add_argument("--interval", type=float, default=0.2)
    a = ap.parse_args()
    boxes = load_obstacle_boxes(config.load()["map"]["obstacle_capture"])
    init = {"blStartX": 160.0, "blStartZ": 80.0, "rdStartX": 80.0, "rdStartZ": 77.0}
    if not a.mid:
        init = json.loads(call(a.player_port, "GET", "/init")[1])
        call(a.player_port, "GET", "/start")
    own = Tank(init["blStartX"], init["blStartZ"], 0.0, boxes)
    en = Tank(init["rdStartX"], init["rdStartZ"], 106.0 if a.mid else 180.0, boxes)
    if a.mid:
        en.tur, own.tur, base = 140.0, 300.0, 1464.0
    else:
        base = 0.0
    frozen = info({"sim_time": 0, "dist_to_player": 260, "player_x": 59.35, "player_z": 27.23, "player_heading": 0, "enemy_x": 135.46,
                   "enemy_y": 9, "enemy_z": 276.87, "enemy_speed": 0, "enemy_turret_world": 180, "enemy_heading": 180}, 0.0)
    t0 = last = time.monotonic()
    nxt, ms, log = t0, [], t0
    while last - t0 < a.seconds:
        now = time.monotonic()
        for _ in range(max(1, int(round((now - last) / 0.02)))):
            for k in (own, en):
                k.step((now - last) / max(1, int(round((now - last) / 0.02))))
        last = now
        if now >= nxt:
            nxt = now + a.interval
            ms.append(call(a.player_port, "POST", "/info", dict(frozen, time=base + now - t0))[2])
            for k, port in ((own, a.player_port), (en, a.enemy_port)):
                _, body, d = call(port, "POST", "/get_action", k.action())
                k.cmd = json.loads(body)
                ms.append(d)
        if now - log > 5:
            log = now
            print(f"t {now - t0:4.0f} 아군 ({own.x:5.1f}, {own.z:5.1f}) {own.path_m:4.0f} m | 적 ({en.x:5.1f}, {en.z:5.1f}) {en.path_m:4.0f} m", flush=True)
        time.sleep(0.01)
    ms.sort()
    print(f"끝. 응답 중앙값 {ms[len(ms) // 2]:.0f} ms, 95% {ms[int(len(ms) * .95)]:.0f} ms, 최대 {ms[-1]:.0f} ms")


if __name__ == "__main__":
    main()
