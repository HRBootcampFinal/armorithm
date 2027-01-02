"""적 기동 예측용 주행 기록 서버 (포트 5000, Simulation 모드, Simple Flat).

적 전차는 Simulation 모드에서 움직이지 않고, Versus 모드에서는 /info 위치가 멈춘다.
적과 같은 전차 모델인 아군 전차를 무작위 기동(직진·선회·가감속·정지·후진)으로 몰고
/info(약 0.5 s, 전체 정밀도)와 /get_action 위치를 기록한다. 예측 오차는 predict_motion.py가 계산한다.

실행 (저장소 루트):
  exp -m experiments.ballistics.drive_maneuvers --minutes 15
결과: data/drive_<run>.csv (/info), data/drive_act_<run>.csv (/get_action 위치와 낸 명령)
"""

import argparse
import csv
import logging
import math
import random
import threading
import time
from pathlib import Path

from flask import Flask, jsonify, request

DATA = Path(__file__).parent / "data"
p = argparse.ArgumentParser()
p.add_argument("--minutes", type=float, default=15.0)
p.add_argument("--seed", type=int, default=7)
A = p.parse_args()
RUN = time.strftime("%Y%m%d_%H%M%S")
random.seed(A.seed)
LO, HI = 40.0, 260.0  # 이 안에서 달림
lock = threading.Lock()
S = {"t0": None, "seg": None, "seg_end": 0.0, "info": None, "nseg": 0}


def append(path, row):
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def new_segment(now):
    kind = random.choices(
        ["straight", "turn", "accel", "stop", "zigzag", "reverse"], [3, 4, 2, 1, 2, 1]
    )[0]
    ws = random.choice([0.3, 0.5, 0.7, 1.0])
    ad = random.choice([0.2, 0.4, 0.7, 1.0]) * random.choice((-1, 1))
    dur = random.uniform(4.0, 10.0)
    S["seg"] = {"kind": kind, "ws": ws, "ad": ad, "t0": now, "dur": dur}
    S["seg_end"] = now + dur
    S["nseg"] += 1
    print(f"[seg {S['nseg']}] {kind} ws={ws} ad={ad:+.1f} {dur:.1f}s")


app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)


@app.route("/init", methods=["GET"])
def init():
    with lock:
        S["t0"] = time.time()
        S["seg"] = None
    print(f"[init] run {RUN}")
    return jsonify({
        "startMode": "start", "blStartX": 150, "blStartY": 10, "blStartZ": 150,
        "rdStartX": 280, "rdStartY": 10, "rdStartZ": 20, "trackingMode": True,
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
    pp = d.get("playerPos") or {}
    with lock:
        S["info"] = d
        seg = S["seg"]["kind"] if S["seg"] else ""
    append(DATA / f"drive_{RUN}.csv", {
        "wall": now, "time": d.get("time"), "x": pp.get("x"), "y": pp.get("y"), "z": pp.get("z"),
        "speed": d.get("playerSpeed"), "body_x": d.get("playerBodyX"), "seg": seg})  # fmt: skip
    return jsonify({"status": "success", "message": "Data received"})


@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True) or {}
    now = time.time()
    act = {"moveWS": {"command": "STOP", "weight": 1.0}, "moveAD": {"command": "", "weight": 0.0},
           "turretQE": {"command": "", "weight": 0.0}, "turretRF": {"command": "", "weight": 0.0}, "fire": False}  # fmt: skip
    with lock:
        if S["info"] is None:
            return jsonify(act)
        if S["t0"] is None:  # 이미 돌고 있는 판에 붙음 (/init 없이)
            S["t0"] = now
            print("[attach]")
        if now - S["t0"] > A.minutes * 60:
            if S["seg"] is not None:
                print("[done]")
                S["seg"] = None
            return jsonify(act)
        pos = d.get("position") or {}
        x, z = pos.get("x", 150.0), pos.get("z", 150.0)
        heading = S["info"].get("playerBodyX", 0.0)
        if S["seg"] is None or now > S["seg_end"]:
            new_segment(now)
        seg = S["seg"]
        k, el = seg["kind"], now - seg["t0"]
        ws, ad = seg["ws"], 0.0
        if k == "turn":
            ad = seg["ad"]
        elif k == "accel":  # 서다 달리다
            ws = ws if int(el / 2.5) % 2 == 0 else 0.0
        elif k == "stop":
            ws = 0.0
        elif k == "zigzag":
            ad = seg["ad"] if int(el / 2.0) % 2 == 0 else -seg["ad"]
        elif k == "reverse":
            ws = -min(ws, 0.5)
        # 맵 가장자리면 가운데로 돌린다 (무작위 기동보다 우선)
        if not (LO < x < HI and LO < z < HI):
            want = math.degrees(math.atan2(150.0 - x, 150.0 - z)) % 360.0
            e = (want - heading + 180.0) % 360.0 - 180.0
            if ws < 0:
                e = (want + 180.0 - heading + 180.0) % 360.0 - 180.0
            ad = max(-1.0, min(1.0, e / 30.0))
            ws = ws if abs(ws) > 0 else 0.5
        if ws > 0:
            act["moveWS"] = {"command": "W", "weight": ws}
        elif ws < 0:
            act["moveWS"] = {"command": "S", "weight": -ws}
        if abs(ad) > 1e-3:
            act["moveAD"] = {"command": "D" if ad > 0 else "A", "weight": round(abs(ad), 3)}
        append(DATA / f"drive_act_{RUN}.csv", {
            "wall": now, "x": x, "y": pos.get("y"), "z": z, "ws": ws, "ad": round(ad, 3), "seg": k})  # fmt: skip
    return jsonify(act)


@app.route("/<path:other>", methods=["GET", "POST"])
def other(other):
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, threaded=True)
