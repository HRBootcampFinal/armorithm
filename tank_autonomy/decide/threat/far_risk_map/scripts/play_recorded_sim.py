"""시뮬레이터 없이 연동을 시험한다: 실제 시뮬레이터 기록(truth.csv)을 같은 HTTP 요청으로 실시간 재생.

  python scripts/play_recorded_sim.py --player-port 5000 --enemy-port 5100 [--seconds 90] [--turret scan]
기록에 아군 포탑 방위가 없어 정해 준다: track = 항상 적 쪽, scan = 15초 적 쪽 / 12초 반대쪽 반복.
"""
import argparse
import csv
import http.client
import json
import math
import os
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
REC = os.path.join(ROOT, "attachments", "tank_server", "tank_server", "logs", "far_20261216_143621", "truth.csv")


def call(port, method, path, body=None):
    t0 = time.perf_counter()
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    c.request(method, path, None if body is None else json.dumps(body), {"Content-Type": "application/json"})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, data, (time.perf_counter() - t0) * 1e3


def info(r, turret):
    f = lambda k: float(r[k])  # noqa: E731
    return {"time": f("sim_time"), "distance": f("dist_to_player"),
            "playerPos": {"x": f("player_x"), "y": 10.0, "z": f("player_z")}, "playerSpeed": 0.0, "playerHealth": 100.0,
            "playerTurretX": turret, "playerTurretY": 0.0, "playerBodyX": f("player_heading"), "playerBodyY": 0.0, "playerBodyZ": 0.0,
            "enemyPos": {"x": f("enemy_x"), "y": f("enemy_y"), "z": f("enemy_z")}, "enemySpeed": f("enemy_speed"),
            "enemyHealth": 100.0, "enemyTurretX": f("enemy_turret_world"), "enemyTurretY": 0.0,
            "enemyBodyX": f("enemy_heading"), "enemyBodyY": 0.0, "enemyBodyZ": 0.0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=REC)
    ap.add_argument("--player-port", type=int, default=5000)
    ap.add_argument("--enemy-port", type=int, default=5100)
    ap.add_argument("--seconds", type=float, default=0.0, help="앞에서부터 이만큼만 (0 = 전체)")
    ap.add_argument("--turret", choices=("track", "scan"), default="scan")
    a = ap.parse_args()
    with open(a.csv, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    print("/init", call(a.player_port, "GET", "/init")[0], "/start", call(a.player_port, "GET", "/start")[0])
    t0, w0, ms = float(rows[0]["sim_time"]), time.monotonic(), []
    for r in rows:
        t = float(r["sim_time"])
        if a.seconds and t - t0 > a.seconds:
            break
        time.sleep(max(0.0, w0 + (t - t0) - time.monotonic()))
        az = math.degrees(math.atan2(float(r["enemy_x"]) - float(r["player_x"]), float(r["enemy_z"]) - float(r["player_z"])))
        if a.turret == "scan" and (t - t0) % 27.0 >= 15.0:
            az += 180.0
        for port, path, body in (
                (a.player_port, "/info", info(r, az % 360.0)),
                (a.player_port, "/get_action", {"position": {"x": float(r["player_x"]), "y": 10.0, "z": float(r["player_z"])},
                                                "turret": {"x": az % 360.0, "y": 0.0}}),
                (a.enemy_port, "/get_action", {"position": {"x": float(r["enemy_x"]), "y": float(r["enemy_y"]), "z": float(r["enemy_z"])},
                                               "turret": {"x": float(r["enemy_turret_world"]), "y": 0.0}})):
            code, _, d = call(port, "POST", path, body)
            ms.append(d)
            if code != 200:
                print(path, code)
    ms.sort()
    print(f"재생 끝. 요청 {len(ms)}건, 응답 시간 중앙값 {ms[len(ms) // 2]:.0f} ms, 95% {ms[int(len(ms) * .95)]:.0f} ms, 최대 {ms[-1]:.0f} ms")


if __name__ == "__main__":
    main()
