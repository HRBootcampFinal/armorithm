# ============================================================
# enemy_dump.py : 적 /get_action 요청 내용 확인용 임시 서버 (포트 5100)
#  - 적은 천천히 직진만 함 (W 0.3)
#  - 받은 요청 JSON을 통째로 파일에 저장하고, 5번마다 화면에 출력
#  - 목적: 적이 움직일 때 요청 안의 어떤 값이 바뀌는지 확인
# ============================================================
import json
import os
import time

from flask import Flask, jsonify, request

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
DUMP_PATH = os.path.join(LOG_DIR, f"enemy_dump_{time.strftime('%Y%m%d_%H%M%S')}.jsonl")

COUNT = {"n": 0}

# 천천히 직진하는 명령
SLOW_FORWARD = {
    "moveWS": {"command": "W", "weight": 0.3},
    "moveAD": {"command": "", "weight": 0.0},
    "turretQE": {"command": "", "weight": 0.0},
    "turretRF": {"command": "", "weight": 0.0},
    "fire": False,
}

app = Flask("enemy_dump")


@app.route("/<path:endpoint>", methods=["GET", "POST"])
def catch_all(endpoint):
    """어떤 주소로 요청이 와도 전부 기록 (get_action 외 다른 요청이 오는지도 확인)"""
    data = request.get_json(silent=True)
    COUNT["n"] += 1
    with open(DUMP_PATH, "a", encoding="utf-8") as f:
        f.write(
            json.dumps(
                {"wall": time.time(), "endpoint": endpoint, "method": request.method, "body": data},
                ensure_ascii=False,
            )
            + "\n"
        )
    # 5번마다 화면 출력
    if COUNT["n"] % 5 == 1:
        print(f"\n📦 #{COUNT['n']} /{endpoint} ({request.method})")
        print(json.dumps(data, ensure_ascii=False, indent=1)[:1500])  # 너무 길면 앞부분만
    if endpoint == "get_action":
        return jsonify(SLOW_FORWARD)
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    print(f"🚀 적 요청 확인용 서버 (포트 5100) | 저장: {DUMP_PATH}")
    app.run(host="0.0.0.0", port=5100, threaded=True)
