"""조준 분해능 실험 서버 (포트 5000, Simulation 모드, 평지에 서서).

1) step: 포탑이 멈춘 상태에서 Q/E(방위) 또는 R/F(고각)를 weight w로 한 틱만 주고 멈춘 뒤
   /info 전체 정밀도로 얼마나 돌았는지 잰다. 회전량 = w x 속도 x 틱 길이인지, 최소 단계가 있는지 본다.
2) loop: 무작위 목표 각도로 닫힌 루프 조준을 한다. weight 하한(wmin)별로
   최종 오차와 걸린 틱 수를 잰다. 목표는 방위 변화 0.5–120°, 고각 -3–9°.

실행 (저장소 루트):
  exp -m experiments.ballistics.aim_resolution --wmins 0.1,0.01 --n 20
그다음 시뮬레이터 Run -> Restart.
결과: data/aimres_<run>.csv (step), data/aimloop_<run>.csv (loop)
"""

import argparse
import csv
import logging
import random
import threading
import time
from pathlib import Path

from flask import Flask, jsonify, request

DATA = Path(__file__).parent / "data"
RATE = {"QE": (40.0, 40.0), "RF": (6.0, 3.5)}  # (+방향, -방향) °/s at weight 1
STILL = 1e-4  # /info 연속 같음 판정 (°)

p = argparse.ArgumentParser()
p.add_argument("--weights", default="0.005,0.01,0.02,0.05,0.1,0.2,0.5,1.0")
p.add_argument("--reps", type=int, default=2)
p.add_argument("--wmins", default="0.1,0.01", help="loop: weight 하한 목록")
p.add_argument("--n", type=int, default=20, help="loop: 하한마다 목표 수")
p.add_argument("--tol", default="0.05,0.02", help="loop: 멈출 오차 방위,고각 (°)")
p.add_argument("--skip-step", action="store_true")
p.add_argument("--seed", type=int, default=1)
A = p.parse_args()
RUN = time.strftime("%Y%m%d_%H%M%S")
random.seed(A.seed)
TOL = dict(zip(("QE", "RF"), (float(v) for v in A.tol.split(","))))

STEPS = [] if A.skip_step else [
    (ax, w, sg) for ax in ("QE", "RF") for w in (float(v) for v in A.weights.split(","))
    for _ in range(A.reps) for sg in (1, -1)
]  # fmt: skip
LOOPS = [(float(wm), k) for wm in A.wmins.split(",") for k in range(A.n)]

lock = threading.Lock()
S = {"info": [], "act": [], "i": 0, "j": 0, "phase": "wait", "pending": None, "t": 0.0, "goal": None,
     "ticks": 0, "log": []}  # fmt: skip


def adiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def append(path, row):
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def tur():
    d = S["info"][-1]
    return d["playerTurretX"], d["playerTurretY"]


def still(n=3):
    """/info n번 연속 포탑 각도가 같고, 그 /info들이 마지막 명령 틱 뒤에 온 것"""
    v = S["info"][-n:]
    if len(v) < n or v[0]["_wall"] < S["t"]:
        return False
    return all(abs(adiff(x["playerTurretX"], v[0]["playerTurretX"])) < STILL
               and abs(x["playerTurretY"] - v[0]["playerTurretY"]) < STILL for x in v)  # fmt: skip


def cmd(ax, err, wmin, dt):
    keys = "EQ" if ax == "QE" else "RF"
    if abs(err) < TOL[ax]:
        return {"command": "", "weight": 0.0}
    rate = RATE[ax][0 if err > 0 else 1]
    w = min(1.0, max(wmin, abs(err) / (rate * dt)))
    return {"command": keys[0] if err > 0 else keys[1], "weight": round(w, 4)}


app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)


@app.route("/init", methods=["GET"])
def init():
    with lock:
        S["phase"], S["t"] = "settle", time.time()
    print(f"[init] run {RUN}: step {len(STEPS)}, loop {len(LOOPS)}")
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
    d.pop("lidarPoints", None)
    d["_wall"] = time.time()
    with lock:
        S["info"] = (S["info"] + [d])[-10:]
    append(DATA / f"aiminfo_{RUN}.csv", {"wall": d["_wall"], "time": d.get("time"),
           "tur_x": d.get("playerTurretX"), "tur_y": d.get("playerTurretY")})  # fmt: skip
    return jsonify({"status": "success", "message": "Data received"})


@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True) or {}
    now = time.time()
    act = {"moveWS": {"command": "STOP", "weight": 1.0}, "moveAD": {"command": "", "weight": 0.0},
           "turretQE": {"command": "", "weight": 0.0}, "turretRF": {"command": "", "weight": 0.0}, "fire": False}  # fmt: skip
    with lock:
        S["act"] = (S["act"] + [now])[-20:]
        if not S["info"] or S["phase"] in ("wait", "done"):
            return jsonify(act)
        gaps = sorted(b - a for a, b in zip(S["act"], S["act"][1:]))
        dt = gaps[len(gaps) // 2] if gaps else 0.53
        t = d.get("turret") or {}
        ax_now = {"QE": t.get("x", tur()[0]), "RF": t.get("y", tur()[1])}

        pend = S["pending"]
        if pend and "t1" not in pend:  # step 명령을 보낸 다음 틱: 틱 길이 기록
            pend["t1"] = now

        if S["phase"] == "settle":
            if still():
                S["phase"] = "step" if S["i"] < len(STEPS) else "loop"
            else:
                return jsonify(act)

        if S["phase"] == "step":
            if pend and still():
                ax, w, sg = STEPS[S["i"]]
                x0, y0 = pend["before"]
                x1, y1 = tur()
                delta = adiff(x1, x0) if ax == "QE" else y1 - y0
                tick = pend["t1"] - pend["t0"]
                rate = RATE[ax][0 if sg > 0 else 1]
                append(DATA / f"aimres_{RUN}.csv", {
                    "axis": ax, "weight": w, "sign": sg, "tick_s": round(tick, 4), "delta_deg": delta,
                    "expect_deg": sg * w * rate * tick, "before_x": x0, "before_y": y0,
                    "after_x": x1, "after_y": y1})  # fmt: skip
                print(
                    f"[step] {ax} w={w} sg={sg:+d} delta={delta:+.4f} expect={sg * w * rate * tick:+.4f} tick={tick:.3f}"
                )
                S["i"] += 1
                S["pending"] = None
                pend = None
            if S["i"] >= len(STEPS):
                S["phase"] = "loop"
            elif pend is None and still():
                ax, w, sg = STEPS[S["i"]]
                if ax == "RF" and not (0.0 < tur()[1] < 6.0):  # 고각 한계 근처면 가운데로 먼저
                    e = 3.0 - tur()[1]
                    act["turretRF"] = cmd("RF", e, 0.05, dt)
                    S["t"] = now
                    return jsonify(act)
                keys = "EQ" if ax == "QE" else "RF"
                act["turret" + ax] = {"command": keys[0] if sg > 0 else keys[1], "weight": w}
                S["pending"] = {"before": tur(), "t0": now}
                S["t"] = now
            return jsonify(act)

        if S["phase"] == "loop":
            if S["j"] >= len(LOOPS):
                S["phase"] = "done"
                print("[done]")
                return jsonify(act)
            wmin, k = LOOPS[S["j"]]
            if S["goal"] is None:
                if not still():
                    return jsonify(act)
                x0, y0 = tur()
                dyaw = random.choice((-1, 1)) * 10 ** random.uniform(-0.3, 2.08)  # 0.5–120°
                S["goal"] = ((x0 + dyaw) % 360.0, random.uniform(-3.0, 9.0))
                S["ticks"], S["start"], S["t0"], S["first_in"] = 0, (x0, y0), now, None
            gx, gy = S["goal"]
            e = {"QE": adiff(gx, ax_now["QE"]), "RF": gy - ax_now["RF"]}
            act["turretQE"] = cmd("QE", e["QE"], wmin, dt)
            act["turretRF"] = cmd("RF", e["RF"], wmin, dt)
            moving = act["turretQE"]["weight"] or act["turretRF"]["weight"]
            if moving:
                S["ticks"] += 1
                S["t"] = now
            elif S["first_in"] is None:
                S["first_in"] = (now, S["ticks"])
            if not moving and still() or S["ticks"] > 80:
                x1, y1 = tur()
                ex, ey = adiff(x1, gx), y1 - gy
                fi = S["first_in"] or (now, S["ticks"])
                append(DATA / f"aimloop_{RUN}.csv", {
                    "wmin": wmin, "k": k, "start_x": S["start"][0], "start_y": S["start"][1],
                    "goal_x": gx, "goal_y": gy, "dyaw": adiff(gx, S["start"][0]), "dpitch": gy - S["start"][1],
                    "final_x": x1, "final_y": y1, "err_x": ex, "err_y": ey, "cmd_ticks": S["ticks"],
                    "t_to_in": round(fi[0] - S["t0"], 3), "timeout": S["ticks"] > 80})  # fmt: skip
                print(
                    f"[loop] wmin={wmin} k={k} dyaw={adiff(gx, S['start'][0]):+.2f} ex={ex:+.4f} ey={ey:+.4f} ticks={S['ticks']} t={fi[0] - S['t0']:.2f}"
                )
                S["j"] += 1
                S["goal"] = None
            return jsonify(act)
    return jsonify(act)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    return jsonify({"status": "OK"})


@app.route("/<path:other>", methods=["GET", "POST"])
def other(other):
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, threaded=True)
