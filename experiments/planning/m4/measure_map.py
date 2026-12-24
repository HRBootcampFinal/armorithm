# ============================================================
# 셀43-2: experiments/planning/m4/measure_map.py  (시뮬레이터가 보내는 장애물 상자를 받아 적는 서버)
#  - 왜: House001·Rock001 의 가로세로는 잰 적이 없음. 시뮬레이터는 맵을 열면 상자를 /update_obstacle 로 보내 줌
#  - 쓰는 법: 이 서버 실행 -> 시뮬레이터에서 Load Map(m4_near_map.map) -> Start -> "[완료]" 가 뜨면 Ctrl+C
#  - 결과: data/maps/m4_near_map_boxes.json (있으면 tank_autonomy.decide.planning.m4.obstacles 가 자동으로 씀)
#  - 상자와 .map 장애물은 '가운데가 가장 가까운 것'끼리 짝지음 (.map 안에 이름이 겹치는 게 있어 이름으로는 못 함)
# ============================================================
import json
import logging
import math
from collections import defaultdict

from flask import Flask, jsonify, request

from tank_autonomy.decide.planning.common.terrain import get_terrain
from tank_autonomy.decide.planning.m4 import obstacles as ob

PORT = 5000
MATCH_MAX = 4.0  # 짝지을 때 허용하는 가운데 거리 (m)
KEYS = [
    ("x_min", "x_max", "z_min", "z_max"),
    ("xMin", "xMax", "zMin", "zMax"),
    ("minX", "maxX", "minZ", "maxZ"),
]
app = Flask(__name__)


def parse(d):
    items = d.get("obstacles", d) if isinstance(d, dict) else d
    out = []
    for o in items if isinstance(items, list) else []:
        for ks in KEYS:
            if all(k in o for k in ks):
                out.append(tuple(float(o[k]) for k in ks))
                break
    return out


def match(boxes, objs):
    """.map 장애물 순서대로 짝지은 상자 목록, 못 짝지은 장애물 이름 목록"""
    pairs = sorted(
        (
            math.dist(
                ((b[0] + b[1]) / 2, (b[2] + b[3]) / 2), (o["position"]["x"], o["position"]["z"])
            ),
            i,
            j,
        )
        for i, o in enumerate(objs)
        for j, b in enumerate(boxes)
    )
    got, used = {}, set()
    for dist, i, j in pairs:
        if dist <= MATCH_MAX and i not in got and j not in used:
            got[i] = boxes[j]
            used.add(j)
    return [got.get(i) for i in range(len(objs))], [
        o["prefabName"] for i, o in enumerate(objs) if i not in got
    ]


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    boxes = parse(request.get_json(force=True, silent=True) or {})
    objs = ob.load_objects()
    if not boxes:
        return jsonify({"status": "success"})
    matched, missing = match(boxes, objs)
    print(
        f"\n[받음] 상자 {len(boxes)}개 / 맵 장애물 {len(objs)}개 / 짝지음 {len(objs) - len(missing)}개"
    )
    if missing:
        print(f"  아직 다 안 옴. 못 찾은 것 {len(missing)}개: {missing[:6]}")
        print("  -> m4_near_map.map 을 연 게 맞는지 확인")
        return jsonify({"status": "success"})
    sizes = defaultdict(list)
    for o, b in zip(objs, matched):
        sizes[ob.kind_of(o["prefabName"])].append((b[1] - b[0], b[3] - b[2]))
    for k, v in sorted(sizes.items()):
        lo = [min(s[n] for s in v) for n in (0, 1)]
        hi = [max(s[n] for s in v) for n in (0, 1)]
        print(
            f"  {k:10s} {len(v):2d}개  x폭 {lo[0]:5.1f}~{hi[0]:5.1f}   z폭 {lo[1]:5.1f}~{hi[1]:5.1f}"
        )
    out = {
        "boxes": [
            {"name": o["prefabName"], "x_min": b[0], "x_max": b[1], "z_min": b[2], "z_max": b[3]}
            for o, b in zip(objs, matched)
        ]
    }
    ob.boxes_path().write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(f"[완료] {len(objs)}개 저장 -> {ob.boxes_path()}\n  Ctrl+C 로 끄면 됩니다")
    return jsonify({"status": "success"})


@app.route("/init", methods=["GET"])
def init():
    T = get_terrain()

    def y(x, z):
        return round(T.height(x, z) + 2.0, 2)

    print("[init] 시뮬레이터 연결됨. 장애물 상자를 기다리는 중...")
    return jsonify(
        {
            "startMode": "start",
            "blStartX": 279,
            "blStartY": y(279, 19),
            "blStartZ": 19,
            "rdStartX": 23,
            "rdStartY": y(23, 276),
            "rdStartZ": 276,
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
    stop = {"command": "STOP", "weight": 1.0}
    none = {"command": "", "weight": 0.0}
    return jsonify(
        {"moveWS": stop, "moveAD": none, "turretQE": none, "turretRF": none, "fire": False}
    )


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@app.route("/<path:_any>", methods=["GET", "POST"])
def other(_any):
    return jsonify({"status": "success", "control": ""})


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    get_terrain()
    print(f"[M4 장애물 측정] port {PORT}\n  시뮬레이터에서 Load Map -> m4_near_map.map -> Start")
    app.run(host="0.0.0.0", port=PORT)
