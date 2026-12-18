# ============================================================
# enemy_stop.py : 적 서버 (포트 5100) - 측정 중에는 가만히 정지
# ============================================================
from flask import Flask, jsonify

app = Flask("enemy_stop")

STOP_ACTION = {
    "moveWS": {"command": "STOP", "weight": 1.0},
    "moveAD": {"command": "", "weight": 0.0},
    "turretQE": {"command": "", "weight": 0.0},
    "turretRF": {"command": "", "weight": 0.0},
    "fire": False,
}


@app.route("/get_action", methods=["POST"])
def get_action():
    # 어떤 요청이 와도 정지 명령만 보냄
    return jsonify(STOP_ACTION)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    return jsonify({"status": "OK"})


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5100)
