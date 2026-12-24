# ============================================================
# 셀37: experiments/planning/tools/probe_turret.py  (포탑 회전 속도 실측 서버, Simulation 모드)
#  - 왜 필요한가
#      M3 다시 정리: "적이 우리를 조준 완료하는 시간(T적) < 우리가 적을 조준 완료하는 시간(T우리)" 이면 불리 -> 도망
#      T = max(좌우 오차 / 좌우 회전 속도, 위아래 오차 / 위아래 회전 속도) 라서 회전 속도를 먼저 알아야 함
#      - 좌우(Q/E): 적 포탑 약 42°/s 는 셀23 때 봤지만 '우리' 포탑은 아직 안 잼
#      - 위아래(R/F): 아직 아무것도 모름 (속도 / 올라가고 내려가는 한계 각도)
#      - weight(0.5 등)를 주면 속도가 비례해서 줄어드는지 -> 조준 마무리를 천천히 할 때 필요
#      (적 전차도 같은 모델이라고 보고, 우리 값을 적에도 씀. 다르면 나중에 적 서버로 한 번 더 확인)
#  - 시험 순서 (시간표, 시작 후 초)
#      0~2    정지                (처음 각도 기록)
#      2~8    E 6초 (weight 1)    -> 좌우 시계방향 속도
#      8~9    정지                -> 멈추라 하면 바로 서는지
#      9~15   Q 6초 (weight 1)    -> 좌우 반시계방향 속도 (E와 같은지)
#      15~16  정지
#      16~20  R 4초 (weight 1)    -> 위아래 속도 + 한계 각도 (한계에 닿으면 각도가 멈춤)
#      20~21  정지
#      21~27  F 6초 (weight 1)    -> 반대 방향 속도 + 반대쪽 한계 각도
#      27~28  정지
#      28~31  E 3초 (weight 0.5)  -> weight 0.5면 속도도 절반인지
#      31~    정지 (끝, 요약 출력)
#  - 각도 읽는 곳 두 군데를 같이 기록 (어느 쪽이 맞는지 아직 모르니까)
#      1) /get_action 요청의 turret (x = 좌우, y = 위아래로 추정)
#      2) /info 의 playerTurretX / playerTurretY (Simulation 모드라 /info 값도 정상)
#      -> 처음 한 번 두 곳의 '키 이름'을 그대로 출력 (이름이 다르면 그걸 보고 고침)
#  - 결과: logs/probe/20_probe_turret.csv + 화면 요약
#  - 실행: python -m experiments.planning.tools.probe_turret  -> 시뮬레이터 Simulation 모드, Load Map(near_map.map) -> Start
# ============================================================
import csv
import logging
import time
from pathlib import Path

from flask import Flask, jsonify, request

BLUE_START = (120.0, 10.0, 200.0)  # 우리 (x, y, z) - 평평한 곳, 포탑만 돌리므로 위치는 상관없음
RED_START = (20.0, 10.0, 280.0)  # 적 (멀리, 방해 안 되게)
SCHEDULE = [  # (끝나는 시각, 단계 이름, 포탑 명령 종류, 명령, weight)
    (2.0, "정지0", "", "", 0.0),
    (8.0, "E", "QE", "E", 1.0),
    (9.0, "정지1", "", "", 0.0),
    (15.0, "Q", "QE", "Q", 1.0),
    (16.0, "정지2", "", "", 0.0),
    (20.0, "R", "RF", "R", 1.0),
    (21.0, "정지3", "", "", 0.0),
    (27.0, "F", "RF", "F", 1.0),
    (28.0, "정지4", "", "", 0.0),
    (31.0, "E_0.5", "QE", "E", 0.5),
]
END_T = SCHEDULE[-1][0] + 1.0  # 마지막 단계 끝나고 1초 더 기다렸다가 요약

LOG_DIR = Path("logs") / "probe"
LOG_DIR.mkdir(parents=True, exist_ok=True)
LOG_PATH = LOG_DIR / "20_probe_turret.csv"

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)
st = {"t0": None, "rows": [], "info": None, "done": False, "last_phase": None, "keys_shown": False}
csv_file = open(LOG_PATH, "w", newline="", encoding="utf-8-sig")  # noqa: SIM115
writer = csv.writer(csv_file)
writer.writerow(["t", "phase", "act_yaw", "act_pitch", "info_yaw", "info_pitch"])


def _phase(t):
    for end, name, kind, cmd, w in SCHEDULE:
        if t < end:
            return name, kind, cmd, w
    return "끝", "", "", 0.0


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _unwrap(vals):
    """좌우 각도 359 -> 1 처럼 넘어가는 걸 이어 붙임 (예: 359, 1 -> 359, 361)"""
    out, prev, add = [], None, 0.0
    for v in vals:
        if prev is not None:
            d = v - prev
            if d > 180:
                add -= 360
            elif d < -180:
                add += 360
        out.append(v + add)
        prev = v
    return out


def _rate(rows, idx, wrap):
    """
    한 단계의 회전 속도 (°/s)
      - 처음 움직이기 시작할 때까지 걸린 시간(반응 지연)은 따로 계산
      - 속도 = 움직이기 시작한 뒤 ~ 한계에 닿기 전까지 '각도 변화 / 시간'
    """
    pts = [(r[0], r[idx]) for r in rows if r[idx] is not None]
    if len(pts) < 3:
        return None
    ts = [p[0] for p in pts]
    vs = _unwrap([p[1] for p in pts]) if wrap else [p[1] for p in pts]
    t_start = ts[0]
    moving = [i for i in range(1, len(vs)) if abs(vs[i] - vs[i - 1]) > 0.05]
    if not moving:
        return {
            "rate": 0.0,
            "lag": None,
            "first": vs[0],
            "last": vs[-1],
            "min": min(vs),
            "max": max(vs),
            "stuck": True,
        }
    lag = ts[moving[0]] - t_start
    i1 = moving[-1]
    # 속도 = 틱마다 잰 속도의 중간값 (첫 틱·한계에 닿는 마지막 틱처럼 '덜 움직인' 틱에 안 흔들리게)
    per = sorted((vs[i] - vs[i - 1]) / max(ts[i] - ts[i - 1], 1e-3) for i in moving)
    rate = per[len(per) // 2]
    stopped_early = (
        i1 < len(vs) - 1 and ts[-1] - ts[i1] > 0.8
    )  # 단계 끝나기 0.8초 넘게 전에 멈춤 = 한계 도달
    return {
        "rate": rate,
        "lag": lag,
        "first": vs[0],
        "last": vs[-1],
        "min": min(vs),
        "max": max(vs),
        "stuck": False,
        "limit": vs[i1] if stopped_early else None,
        "change": vs[-1] - vs[0],
    }


def _summary():
    rows = st["rows"]
    by = {}
    for r in rows:
        by.setdefault(r[1], []).append(r)
    print("\n================ 포탑 실측 요약 ================")
    print(
        "  (act = /get_action 의 turret, info = /info 의 playerTurret / 같은 값이면 둘 다 믿을 만함)"
    )
    print(
        "  (첫 움직임 0.5초 안팎 = 명령이 한 틱 뒤에 반영되는 것, 지연이 더 길면 포탑 자체 반응 지연)"
    )
    for name, idxs, wrap in (
        ("E", (2, 4), True),
        ("Q", (2, 4), True),
        ("R", (3, 5), False),
        ("F", (3, 5), False),
        ("E_0.5", (2, 4), True),
    ):
        for idx, src in zip(idxs, ("act", "info")):
            r = _rate(by.get(name, []), idx, wrap)
            if r is None:
                print(f"  {name:5s} [{src:4s}] 값 없음")
                continue
            rate = "-" if r["rate"] is None else f"{r['rate']:+.1f}°/s"
            lag = "-" if r["lag"] is None else f"{r['lag']:.2f}초"
            lim = "" if not r.get("limit") else f" / 한계 {r['limit']:.1f}°에서 멈춤"
            if wrap:  # 좌우는 0~360으로 보여 주고, 총 회전량을 따로 표시
                span = f"{r['first'] % 360:.1f}° -> {r['last'] % 360:.1f}° (총 {r.get('change', 0.0):+.1f}°)"
            else:  # 위아래는 한계 각도를 보려고 최소·최대도 표시
                span = f"{r['first']:.1f}° -> {r['last']:.1f}° (최소 {r['min']:.1f}, 최대 {r['max']:.1f})"
            print(
                f"  {name:5s} [{src:4s}] 속도 {rate} / 첫 움직임 {lag} 뒤 / {span}{lim}"
                f"{' / 안 움직임' if r['stuck'] else ''}"
            )
    # 정지 명령 후 더 돈 각도 (관성 확인)
    #  정지 단계 첫 샘플은 '마지막 E/Q 명령'의 결과라서 빼고, 그다음부터 변한 양만 봄
    for stop, prev in (("정지1", "E"), ("정지2", "Q")):
        s = [r[2] for r in by.get(stop, []) if r[2] is not None]
        p = [r[2] for r in by.get(prev, []) if r[2] is not None]
        if s and p:
            u = _unwrap(p + s)
            print(
                f"  {stop}: '{prev}' 멈추라고 한 뒤 더 돈 각도 {u[-1] - u[len(p)]:+.1f}° (0에 가까우면 바로 섬)"
            )
    print(f"[저장] {LOG_PATH}")
    print("================================================\n")


@app.route("/init", methods=["GET"])
def init():
    st.update(t0=None, rows=[], info=None, done=False, last_phase=None)
    print(f"[init] 우리 {BLUE_START[0::2]} / 포탑 시험 시작")
    return jsonify(
        {
            "startMode": "start",
            "blStartX": BLUE_START[0],
            "blStartY": BLUE_START[1],
            "blStartZ": BLUE_START[2],
            "rdStartX": RED_START[0],
            "rdStartY": RED_START[1],
            "rdStartZ": RED_START[2],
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


@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True, silent=True) or {}
    now = time.time()
    if st["t0"] is None:
        st["t0"] = now
    t = now - st["t0"]
    name, kind, cmd, w = _phase(t)

    tur = d.get("turret") if isinstance(d.get("turret"), dict) else {}
    if not st["keys_shown"]:
        st["keys_shown"] = True
        print(f"[키 확인] /get_action turret = {d.get('turret')}")
        info = st["info"] or {}
        print(
            f"[키 확인] /info 중 'urret' 들어간 키 = { {k: v for k, v in info.items() if 'urret' in k} }"
        )
    info = st["info"] or {}
    row = (
        t,
        name,
        _num(tur.get("x")),
        _num(tur.get("y")),
        _num(info.get("playerTurretX")),
        _num(info.get("playerTurretY")),
    )
    st["rows"].append(row)
    writer.writerow([f"{t:.2f}", name, *row[2:]])
    csv_file.flush()

    if name != st["last_phase"]:
        st["last_phase"] = name
        print(
            f"[{t:5.1f}초] 단계: {name} ({cmd or 'STOP'} {w if cmd else ''}) / 지금 좌우 {row[2]} 위아래 {row[3]}"
        )
    if t >= END_T and not st["done"]:
        st["done"] = True
        _summary()

    return jsonify(
        {
            "moveWS": {"command": "STOP", "weight": 1.0},
            "moveAD": {"command": "", "weight": 0.0},
            "turretQE": {
                "command": cmd if kind == "QE" else "",
                "weight": w if kind == "QE" else 0.0,
            },
            "turretRF": {
                "command": cmd if kind == "RF" else "",
                "weight": w if kind == "RF" else 0.0,
            },
            "fire": False,
        }
    )


@app.route("/info", methods=["POST"])
def info():
    st["info"] = (
        request.get_json(force=True, silent=True) or {}
    )  # 가장 최근 /info 를 저장해 두고 get_action 때 같이 기록
    return jsonify({"status": "success", "control": ""})


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@app.route("/update_obstacle", methods=["POST"])
@app.route("/collision", methods=["POST"])
@app.route("/update_bullet", methods=["POST"])
@app.route("/set_destination", methods=["POST"])
@app.route("/detect", methods=["POST"])
@app.route("/stereo_image", methods=["POST"])
def ignore():
    return jsonify({"status": "success"})


if __name__ == "__main__":
    print(f"[포탑 실측] Simulation 모드 / 포트 5000 / 기록 {LOG_PATH}")
    print(
        "  시뮬레이터: Mode = Simulation -> Load Map(near_map.map) -> Start -> 약 33초 후 요약이 나오면 Ctrl+C"
    )
    try:
        app.run(host="0.0.0.0", port=5000)
    finally:
        csv_file.close()
