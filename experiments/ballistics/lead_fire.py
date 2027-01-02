"""리드 사격 실사격 확인: 가상 이동 표적 (포트 5000, Simulation 모드, Simple Flat).

적은 Simulation 모드에서 움직이지 않으므로 서버 안에 가상 표적(벽시계 시각의 함수)을 둔다.
예측은 참값을 쓴다(적 기동 예측 오차는 motion_prediction.md에서 따로 봤다). 그래서 이 실험은
실제 포탑 제어(0.534 s 틱, 포탑 각도 추정)·발사 시각·탄도가 리드 계산대로 되는지만 본다.

틱마다: 포탑 각도 = 최신 /info 각도 + 그 뒤 보낸 명령만큼 돈 양(추정).
  lead.predicted_miss(지금 포신각) <= 0.5 m 이면 쏜다(그 틱은 포탑 명령 없음).
  아니면 다음 틱에 쏠 해(lead.solve_lead, latency = 틱)로 weight = 남은 각 / (속도 × 틱)만큼 돌린다.
발사 뒤 포탑은 멈춰 두고, 다음 /info의 실제 포탑 각도로 궤적을 다시 그려 가상 표적에 맞았는지 본다(--analyze).

실행 (저장소 루트):
  uv run --with flask==3.1.3 python -u -m experiments.ballistics.lead_fire --n 12
  uv run --with numpy python -m experiments.ballistics.lead_fire --analyze
결과: data/leadfire_<run>.csv (발마다 한 행), data/leadfire_info_<run>.csv (/info 원본)
"""

import argparse
import csv
import glob
import itertools
import json
import logging
import math
import random
import threading
import time
from pathlib import Path

import numpy as np

from experiments.ballistics.ballistics import CONST as C
from experiments.ballistics.ballistics import aim_at, barrel_direction, hull_rotation
from experiments.ballistics.lead import (
    AIM_HEIGHT,
    PITCH_RATE,
    YAW_RATE,
    Own,
    adiff,
    predicted_miss,
    solve_lead,
)

DATA = Path(__file__).parent / "data"
START = (150.0, 150.0)
RELOAD = 6.5  # 발사 후 다음 발까지 (s)
TRACK_LIMIT = 12.0  # 한 발 추적 제한 (s)
FIRE_TOL = 0.5  # 예측 최근접 거리 (m)
HALF_W, HALF_L, TOP = 1.85, 2.07, 1.2
SCENARIOS = [
    "cross60_10",
    "cross60_19",
    "cross35_15",
    "approach100_15",
    "recede50_10",
    "circle80_15",
]


# ---------------- 가상 표적 ----------------


def target_fn(sc, own_xz, y0):
    """sc: dict(kind, rot). 반환: f(t) -> 적 위치 (x, y, z) (겨냥 높이 제외), t = 표적 시작부터 초"""
    kind, rot = sc["kind"], math.radians(sc["rot"])
    ox, oz = own_xz

    def world(a, b):  # 아군 기준 국소 좌표 (a = 오른쪽, b = 앞) -> 월드, rot만큼 돌림
        return ox + a * math.cos(rot) + b * math.sin(rot), oz - a * math.sin(rot) + b * math.cos(
            rot
        )

    if kind.startswith("cross"):
        d, v = (float(x) for x in kind[5:].split("_"))
        v = 19.5 if v == 19 else v
        a0 = -v * 2.5  # 2.5 s 뒤 정면을 지남
        path = lambda t: (a0 + v * t, d)
    elif kind.startswith("approach"):
        d, v = (float(x) for x in kind[8:].split("_"))
        path = lambda t: (8.0, d - v * t)
    elif kind.startswith("recede"):
        d, v = (float(x) for x in kind[6:].split("_"))
        path = lambda t: (-8.0, d + v * t)
    elif kind.startswith("circle"):
        d, v = (float(x) for x in kind[6:].split("_"))
        r = 30.0
        w = v / r
        path = lambda t: (r * math.cos(w * t), d + r * math.sin(w * t))
    else:
        raise ValueError(kind)

    def f(t):
        a, b = path(t)
        x, z = world(a, b)
        return np.array([x, y0, z])

    return f


def heading_at(f, t, eps=0.05):
    d = f(t + eps) - f(t - eps)
    return math.degrees(math.atan2(d[0], d[2])) % 360.0


# ---------------- 서버 ----------------


def serve(args):
    from flask import Flask, jsonify, request

    run = time.strftime("%Y%m%d_%H%M%S")
    shots_csv, info_csv = DATA / f"leadfire_{run}.csv", DATA / f"leadfire_info_{run}.csv"
    tick_csv = DATA / f"leadfire_tick_{run}.csv"  # 틱마다 /get_action의 turret 값과 추정값
    rnd = random.Random(args.seed)
    plan = [
        {"kind": SCENARIOS[i % len(SCENARIOS)], "rot": rnd.uniform(0, 360)} for i in range(args.n)
    ]
    lock = threading.Lock()
    S = {
        "info": [],
        "cmds": [],
        "acts": [],
        "phase": "settle",
        "i": 0,
        "T0": None,
        "shot": None,
        "t_last_fire": 0.0,
        "raw": False,
    }

    def append(path, row):
        new = not path.exists()
        with open(path, "a", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)

    def tick_dt():
        a = S["acts"]
        g = sorted(b - x for x, b in itertools.pairwise(a))
        return g[len(g) // 2] if g else 0.534

    def turret_est(now):
        """최신 /info 포탑 각도 + 그 뒤 보낸 명령이 돌린 양"""
        inf = S["info"][-1]
        az, el, wi = inf["playerTurretX"], inf["playerTurretY"], inf["_wall"]
        for tc, t_end, raz, rel in S["cmds"]:
            ov = max(0.0, min(t_end, now) - max(tc, wi))
            az += raz * ov
            el += rel * ov
        return az % 360.0, el

    app = Flask(__name__)
    logging.getLogger("werkzeug").setLevel(logging.ERROR)

    @app.route("/init", methods=["GET"])
    def init():
        print(f"[init] run {run}")
        return jsonify({
            "startMode": "start", "blStartX": START[0], "blStartY": 10, "blStartZ": START[1],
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
        d["_wall"] = now
        with lock:
            S["info"] = (S["info"] + [d])[-50:]
            pp = d.get("playerPos") or {}
            append(info_csv, {"wall": now, "time": d.get("time"), "x": pp.get("x"), "y": pp.get("y"), "z": pp.get("z"),
                              "tur_x": d.get("playerTurretX"), "tur_y": d.get("playerTurretY"), "body_x": d.get("playerBodyX"),
                              "body_y": d.get("playerBodyY"), "body_z": d.get("playerBodyZ"), "speed": d.get("playerSpeed")})  # fmt: skip
            sh = S["shot"]
            if (
                sh is not None and "act_az" not in sh and now > sh["fire_wall"] + 0.05
            ):  # 발사 뒤 첫 /info: 실제 포신각
                sh["act_az"], sh["act_el"], sh["act_info_wall"] = (
                    d["playerTurretX"],
                    d["playerTurretY"],
                    now,
                )
        return jsonify({"status": "success", "message": "Data received"})

    def finish(sh, note=""):
        sh["note"] = (sh.get("note", "") + " " + note).strip()
        row = {k: sh.get(k, "") for k in ("shot", "kind", "rot", "T0", "own_x", "own_y", "own_z", "hull_yaw", "hull_pitch", "hull_roll",
                                          "fire_wall", "est_az", "est_el", "req_az", "req_el", "lead_az", "lead_el", "lead_t_flight", "pred_miss",
                                          "act_az", "act_el", "act_info_wall", "impact_x", "impact_y", "impact_z", "impact_obj",
                                          "impact_wall", "n_ticks", "note")}  # fmt: skip
        append(shots_csv, row)
        print(
            f"[shot {sh['shot']}] {sh['kind']} {sh.get('note', '')} impact=({sh.get('impact_x', '')}, {sh.get('impact_z', '')})"
        )

    @app.route("/get_action", methods=["POST"])
    def get_action():
        d = request.get_json(force=True) or {}
        now = time.time()
        act = {"moveWS": {"command": "STOP", "weight": 1.0}, "moveAD": {"command": "", "weight": 0.0},
               "turretQE": {"command": "", "weight": 0.0}, "turretRF": {"command": "", "weight": 0.0}, "fire": False}  # fmt: skip
        with lock:
            if not S["raw"]:
                S["raw"] = True
                print(f"[get_action raw] {json.dumps(d)[:400]}")
            S["acts"] = (S["acts"] + [now])[-20:]
            if S["cmds"] and S["cmds"][-1][1] > now:  # 새 응답이 나가면 이전 명령은 여기서 끝남
                tc, _, raz, rel = S["cmds"][-1]
                S["cmds"][-1] = (tc, now, raz, rel)
            if not S["info"]:
                return jsonify(act)
            dt = tick_dt()
            inf = S["info"][-1]
            pp = inf["playerPos"]
            ph = S["phase"]
            if ph == "settle":  # 멈춘 뒤 시작
                if abs(inf.get("playerSpeed", 1.0)) < 0.05 and len(S["acts"]) > 3:
                    S["phase"], S["T0"] = "track", None
                return jsonify(act)
            if ph in ("flying", "done"):
                if ph == "flying" and now - S["shot"]["fire_wall"] > 8.0:  # 착탄 보고 없음
                    finish(S["shot"], "no_impact")
                    S["shot"], S["phase"] = None, "reload"
                return jsonify(act)
            if ph == "reload":
                if now - S["t_last_fire"] >= RELOAD and (
                    S["shot"] is None or "act_az" in S["shot"]
                ):
                    S["i"] += 1
                    S["phase"], S["T0"], S["shot"] = (
                        ("done" if S["i"] >= len(plan) else "track"),
                        None,
                        None,
                    )
                    if S["phase"] == "done":
                        print("[done]")
                return jsonify(act)
            # track
            sc = plan[S["i"]]
            own_xz, y0 = (pp["x"], pp["z"]), pp["y"]
            if S["T0"] is None:
                S["T0"], S["n_ticks"] = now, 0
                S["f"] = target_fn(sc, own_xz, y0)
                print(f"[track {S['i']}] {sc['kind']} rot={sc['rot']:.0f}")
            S["n_ticks"] += 1
            trel = now - S["T0"]
            f = S["f"]
            tg = lambda t: f(trel + t) + np.array([0.0, AIM_HEIGHT, 0.0])
            az, el = turret_est(now)
            rt = d.get("turret") or {}
            append(tick_csv, {"wall": now, "req_x": rt.get("x"), "req_y": rt.get("y"), "est_az": az, "est_el": el,
                              "info_x": inf["playerTurretX"], "info_y": inf["playerTurretY"], "info_wall": inf["_wall"]})  # fmt: skip
            if args.use_req and "x" in rt:  # /get_action이 주는 지금 포탑 각도를 쓴다
                az, el = rt["x"] % 360.0, rt["y"]
            own = Own(
                (pp["x"], pp["y"], pp["z"]),
                az,
                el,
                inf["playerBodyX"],
                inf["playerBodyY"],
                inf["playerBodyZ"],
            )
            base = {"shot": S["i"], "kind": sc["kind"], "rot": round(sc["rot"], 2), "T0": S["T0"], "own_x": pp["x"], "own_y": pp["y"],
                    "own_z": pp["z"], "hull_yaw": inf["playerBodyX"], "hull_pitch": inf["playerBodyY"], "hull_roll": inf["playerBodyZ"]}  # fmt: skip
            if trel > TRACK_LIMIT:
                finish({**base, "n_ticks": S["n_ticks"]}, "timeout")
                S["phase"], S["shot"] = "reload", None
                return jsonify(act)
            L = solve_lead(own, tg, latency=0.0, include_slew=False)
            if L.ok and now - S["t_last_fire"] >= RELOAD:
                pm = predicted_miss(own, tg)[0]
                if pm <= FIRE_TOL:
                    act["fire"] = True
                    S["t_last_fire"] = now
                    S["shot"] = {**base, "fire_wall": now, "est_az": az, "est_el": el, "req_az": rt.get("x"), "req_el": rt.get("y"), "lead_az": L.az, "lead_el": L.el,
                                 "lead_t_flight": L.t_flight, "pred_miss": pm, "n_ticks": S["n_ticks"]}  # fmt: skip
                    S["phase"] = "flying"
                    print(
                        f"[fire {S['i']}] t={trel:.2f} est=({az:.2f},{el:.2f}) lead=({L.az:.2f},{L.el:.2f}) pm={pm:.2f}"
                    )
                    return jsonify(act)
            Ln = solve_lead(own, tg, latency=dt, include_slew=False)
            cand = [x for x in (Ln, L) if x.az is not None]
            if cand:
                goal_az, goal_el = cand[0].az, cand[0].el
            else:
                a = aim_at(tg(0.0), own.at(0.0))
                if a is None:
                    return jsonify(act)
                goal_az, goal_el = a
            goal_el = min(max(goal_el, -5.0), 10.0)
            eaz, eel = adiff(goal_az, az), goal_el - el
            waz = min(1.0, abs(eaz) / (YAW_RATE * dt))
            wel = min(1.0, abs(eel) / (PITCH_RATE * dt))
            if waz > 1e-4:
                act["turretQE"] = {"command": "E" if eaz > 0 else "Q", "weight": round(waz, 4)}
            if wel > 1e-4:
                act["turretRF"] = {"command": "R" if eel > 0 else "F", "weight": round(wel, 4)}
            S["cmds"] = (
                S["cmds"]
                + [
                    (
                        now,
                        now + dt,
                        math.copysign(waz * YAW_RATE, eaz),
                        math.copysign(wel * PITCH_RATE, eel),
                    )
                ]
            )[-20:]
        return jsonify(act)

    @app.route("/update_bullet", methods=["POST"])
    def update_bullet():
        b = request.get_json(force=True) or {}
        now = time.time()
        with lock:
            sh = S["shot"]
            if S["phase"] == "flying" and sh is not None:
                sh.update(
                    {
                        "impact_x": b.get("x"),
                        "impact_y": b.get("y"),
                        "impact_z": b.get("z"),
                        "impact_obj": b.get("hit"),
                        "impact_wall": now,
                    }
                )
                S["phase"] = "reload"
                if (
                    "act_az" not in sh
                ):  # 실제 포신각은 다음 /info에서. reload 동안 기다렸다가 적는다
                    threading.Timer(1.2, lambda s=sh: finish(s)).start()
                else:
                    finish(sh)
            else:
                print(f"[stray] {b}")
        return jsonify({"status": "OK"})

    @app.route("/<path:other>", methods=["GET", "POST"])
    def other(other):
        return jsonify({"status": "OK"})

    print(f"[plan] {[p['kind'] for p in plan]}")
    app.run(host="0.0.0.0", port=5000, threaded=True)


# ---------------- 분석 ----------------


def shell(own_pos, az, el, hull):
    u = barrel_direction(az, el, *hull)
    m = np.asarray(own_pos) + hull_rotation(*hull) @ np.array([C.px, C.h, C.pz]) + C.d * u
    return m, C.v0 * u


def analyze(files):
    print("# 리드 사격 실사격 (가상 이동 표적)\n")
    print(
        "실제 포신각은 발사 뒤 첫 /info 값이다. '지면 착탄 차'는 그 포신각으로 모델이 계산한 지면 착탄점과 실제 착탄점의 수평 거리다."
    )
    print(
        "'가상 최근접'은 그 포신각·발사 시각으로 그린 궤적이 가상 표적 겨냥점(높이 0.6 m)에 가장 가까이 간 거리, '명중'은 히트박스 통과 여부다.\n"
    )
    for f in files:
        with open(f, encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        req = bool(rows) and all(
            r.get("req_az")
            and r.get("est_az")
            and abs(float(r["req_az"]) - float(r["est_az"])) < 1e-6
            for r in rows
            if r.get("fire_wall")
        )
        src = "/get_action의 turret 값" if req else "/info 각도 + 보낸 명령으로 추정"
        print(f"## {Path(f).name} (포탑 각도: {src})\n")
        analyze_rows(rows)
        print()


def analyze_rows(rows):
    print(
        "| 발 | 표적 | 추적 틱 | 발사까지 (s) | 사격 판단에 쓴 포신각 - 실제 방위 / 고각 (°) | 지면 착탄 차 (m) | 착탄 시각 차 (s) | 가상 최근접 (m) | 명중 | 비고 |"
    )
    print("|---|---|---|---|---|---|---|---|---|---|")
    stats = {"n": 0, "hit": 0, "miss": [], "gnd": [], "daz": [], "del": []}
    for r in rows:
        if not r.get("fire_wall"):
            print(
                f"| {r['shot']} | {r['kind']} | {r['n_ticks']} | — | — | — | — | — | 못 쏨 | {r['note']} |"
            )
            stats["n"] += 1
            continue
        own = np.array([float(r["own_x"]), float(r["own_y"]), float(r["own_z"])])
        hull = (float(r["hull_yaw"]), float(r["hull_pitch"]), float(r["hull_roll"]))
        f = target_fn({"kind": r["kind"], "rot": float(r["rot"])}, (own[0], own[2]), own[1])
        t_fire = float(r["fire_wall"]) - float(r["T0"])
        daz = adiff(float(r["est_az"]), float(r["act_az"])) if r["act_az"] else float("nan")
        dl = float(r["est_el"]) - float(r["act_el"]) if r["act_el"] else float("nan")
        az, el = (
            (float(r["act_az"]), float(r["act_el"]))
            if r["act_az"]
            else (float(r["est_az"]), float(r["est_el"]))
        )
        m, v = shell(own, az, el, hull)
        # 지면 착탄 (아군 높이 - 0.13, ballistics.trajectory와 같음)
        gy = own[1] - 0.13
        tg_ = (v[1] + math.sqrt(v[1] ** 2 + 2 * C.g * (m[1] - gy))) / C.g
        gp = m + v * tg_ + np.array([0, -0.5 * C.g * tg_**2, 0])
        gnd = (
            math.hypot(gp[0] - float(r["impact_x"]), gp[2] - float(r["impact_z"]))
            if r["impact_x"]
            else float("nan")
        )
        dtime = (
            (float(r["impact_wall"]) - float(r["fire_wall"])) - (tg_ + C.tau)
            if r["impact_wall"]
            else float("nan")
        )
        hit, best = False, 1e9
        for s in np.arange(0.0, tg_, 0.002):
            p = m + v * s + np.array([0, -0.5 * C.g * s * s, 0])
            e = f(t_fire + s + C.tau)
            rel = p - e
            h = math.radians(heading_at(f, t_fire + s + C.tau))
            lon = rel[0] * math.sin(h) + rel[2] * math.cos(h)
            lat = rel[0] * math.cos(h) - rel[2] * math.sin(h)
            hit = hit or (abs(lat) <= HALF_W and abs(lon) <= HALF_L and 0.0 <= rel[1] <= TOP)
            best = min(best, float(np.linalg.norm(rel - np.array([0, AIM_HEIGHT, 0]))))
        stats["n"] += 1
        stats["hit"] += hit
        stats["miss"].append(best)
        if not math.isnan(gnd):
            stats["gnd"].append(gnd)
        if not math.isnan(daz):
            stats["daz"].append(abs(daz))
            stats["del"].append(abs(dl))
        print(f"| {r['shot']} | {r['kind']} | {r['n_ticks']} | {t_fire:.2f} | {daz:+.3f} / {dl:+.3f} | {gnd:.2f} | {dtime:+.3f} | {best:.2f} | "
              f"{'명중' if hit else '빗나감'} | {r['note']} |")  # fmt: skip
    print()
    if stats["miss"]:
        print(f"- 쏜 발 {len(stats['miss'])} / 전체 {stats['n']}, 가상 명중 {stats['hit']}발.")
        print(
            f"- 가상 최근접 평균 {np.mean(stats['miss']):.2f} m, 최대 {max(stats['miss']):.2f} m."
        )
    if stats["gnd"]:
        print(f"- 지면 착탄 차 평균 {np.mean(stats['gnd']):.2f} m, 최대 {max(stats['gnd']):.2f} m.")
    if stats["daz"]:
        print(
            f"- 포신각 추정 오차 |방위| 평균 {np.mean(stats['daz']):.3f}°, 최대 {max(stats['daz']):.3f}° / |고각| 평균 {np.mean(stats['del']):.3f}°, 최대 {max(stats['del']):.3f}°."
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument(
        "--use-req",
        action="store_true",
        help="포탑 각도로 /get_action의 turret 값을 쓴다 (기본: /info + 명령 추정)",
    )
    ap.add_argument(
        "--analyze", nargs="*", default=None, help="분석할 leadfire_<run>.csv (없으면 전부)"
    )
    a = ap.parse_args()
    if a.analyze is not None:
        analyze(a.analyze or sorted(glob.glob(str(DATA / "leadfire_2*.csv"))))
    else:
        serve(a)


if __name__ == "__main__":
    main()
