# ============================================================
# 셀49-11: experiments/planning/m5/viewer.py  (M5 원거리 시험 실시간 화면 + 기록 다시 보기)
#  - 사용자 (2026-12-23): "이번에 한 테스트 실시간으로 시각화해주는거 만들어줘"
#  - 실시간: experiments/planning/m5/enemy_m5_run 이 켜지면 http://127.0.0.1:5070 (TANK_VIEW_PORT) 에서 0.5초마다 갱신
#  - 기록: logs/M5/view_<시각>.jsonl (한 줄 = 한 틱). experiments/planning/m5/view_replay.py 로 같은 화면에서 다시 봄
#  - 그리는 것: 팀 위험도 지도(2 m 칸), 장애물, 적 영역, 출발·도착, 계획 경로, 지나온 길, 우리 전차(+카메라 시야 48.7°),
#              적 실제 위치·차체·포신(빨강, 판단에는 안 씀), 팀이 본 적 위치·포신(주황), E18 예측 원(보라), 판단 이유
# ============================================================
import base64
import json
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HTML = Path(__file__).with_name("viewer.html")


def risk_b64(risk):
    """팀 위험도 (300 z, 300 x) 0~1 -> 2 m 칸 최대값 150x150 uint8 base64"""
    r = np.asarray(risk, float)[:300, :300].reshape(150, 2, 150, 2).max(axis=(1, 3))
    return base64.b64encode(np.clip(np.rint(r * 255), 0, 255).astype(np.uint8).tobytes()).decode()


class Viewer:
    def __init__(self, meta, port=5070, save_dir=None):
        self.meta = meta
        self.port = port
        self.lock = threading.Lock()
        self.last = None
        self.route_id = 0
        self.route = None
        self.risk_seq = None
        self.risk = None
        save_dir = Path(save_dir or ROOT / "logs" / "M5")
        save_dir.mkdir(parents=True, exist_ok=True)
        self.path = save_dir / f"view_{time.strftime('%m%d_%H%M%S')}.jsonl"
        self.f = open(self.path, "w", encoding="utf-8")  # noqa: SIM115
        self.f.write(json.dumps({"meta": meta}, ensure_ascii=False) + "\n")

    def reset(self):
        with self.lock:
            self.last, self.route, self.risk_seq, self.risk = None, None, None, None
            self.f.write(json.dumps({"reset": True}) + "\n")

    def set_route(self, pts):
        pts = [[round(float(x), 1), round(float(z), 1)] for x, z in pts[::3]] + [
            [round(float(pts[-1][0]), 1), round(float(pts[-1][1]), 1)]
        ]
        with self.lock:
            self.route_id += 1
            self.route = pts

    def push(self, fr, team_msg=None):
        """fr: 한 틱 정보 dict. team_msg: TeamRisk.latest() (위험도 지도가 바뀌었을 때만 지도를 실음)"""
        with self.lock:
            fr = dict(fr, route_id=self.route_id)
            rec = dict(fr)
            if self.route is not None and getattr(self, "_saved_route", None) != self.route_id:
                rec["route"] = self.route
                self._saved_route = self.route_id
            if team_msg is not None and team_msg.get("seq") != self.risk_seq:
                self.risk_seq = team_msg["seq"]
                self.risk = risk_b64(team_msg["risk"])
                rec["risk"] = self.risk
            fr["risk_seq"] = self.risk_seq
            self.last = fr
            self.f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self.f.flush()

    # ---- 실시간 HTTP
    def state(self, have_seq=None, have_route=None):
        with self.lock:
            if self.last is None:
                return {"meta": self.meta, "frame": None}
            out = {"meta": self.meta, "frame": self.last}
            if have_seq != str(self.risk_seq):
                out["risk"] = self.risk
            if have_route != str(self.route_id):
                out["route"] = self.route
            return out

    def serve(self):
        from flask import Flask, jsonify, request

        app = Flask("m5_viewer")

        @app.route("/")
        def index():
            return HTML.read_text(encoding="utf-8")

        @app.route("/state")
        def state():
            return jsonify(self.state(request.args.get("seq"), request.args.get("route")))

        import logging

        logging.getLogger("werkzeug").setLevel(logging.ERROR)
        th = threading.Thread(
            target=lambda: app.run("127.0.0.1", self.port, threaded=True, use_reloader=False),
            daemon=True,
        )
        th.start()
        return th


def serve_replay(path, port=5070):
    """기록 파일(view_*.jsonl) 전체를 /frames 로 줌 -> 같은 화면에서 슬라이더로 다시 봄"""
    from flask import Flask, jsonify

    lines = [
        json.loads(s) for s in Path(path).read_text(encoding="utf-8").splitlines() if s.strip()
    ]
    meta = next(x["meta"] for x in lines if "meta" in x)
    frames = [x for x in lines if "t" in x]
    app = Flask("m5_replay")

    @app.route("/")
    def index():
        return HTML.read_text(encoding="utf-8")

    @app.route("/frames")
    def all_frames():
        return jsonify({"meta": meta, "frames": frames, "file": str(path)})

    import logging

    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    print(f"[다시 보기] {path} ({len(frames)}틱) -> http://127.0.0.1:{port}", flush=True)
    app.run("127.0.0.1", port, threaded=True, use_reloader=False)


class _Follow:
    """셀49-16: logs/M5/view_*.jsonl 중 가장 새 판을 따라가며 읽음 (판이 진행 중이면 새 줄이 계속 붙음)"""

    def __init__(self, fixed=None):
        self.fixed = Path(fixed) if fixed else None
        self.lock = threading.Lock()
        self.path, self.pos, self.meta, self.frames, self.buf = None, 0, None, [], ""

    def _latest(self):
        if self.fixed:
            return self.fixed
        c = list((ROOT / "logs" / "M5").glob("view_*.jsonl"))
        return max(c, key=lambda q: q.stat().st_mtime) if c else None

    def poll(self):
        with self.lock:
            p = self._latest()
            if p is None:
                return
            if p != self.path:  # 새 판 -> 처음부터
                self.path, self.pos, self.meta, self.frames, self.buf = p, 0, None, [], ""
            with open(p, "r", encoding="utf-8") as f:
                f.seek(self.pos)
                chunk = f.read()
                self.pos = f.tell()
            self.buf += chunk
            *done, self.buf = self.buf.split("\n")
            for s in done:
                if not s.strip():
                    continue
                try:
                    x = json.loads(s)
                except ValueError:
                    continue
                if "meta" in x:
                    self.meta = x["meta"]
                elif "reset" in x:
                    self.frames.append(
                        {"reset": True, "t": self.frames[-1]["t"] if self.frames else 0.0}
                    )
                elif "t" in x:
                    self.frames.append(x)


def serve_always(port=5070, fixed=None):
    """셀49-16: 시뮬레이터 서버와 따로 도는 화면. 가장 새 판을 보여 주고, 판이 진행 중이면 실시간으로 따라감.
    서버를 꺼도 화면은 그대로 (끝난 판은 슬라이더로 다시 봄). 새 판을 시작하면 그 판으로 자동으로 넘어감"""
    from flask import Flask, jsonify, request

    F = _Follow(fixed)
    app = Flask("m5_view")

    @app.route("/")
    def index():
        return HTML.read_text(encoding="utf-8")

    @app.route("/frames")
    def frames():
        F.poll()
        since = int(request.args.get("since", 0))
        same = request.args.get("file") == (F.path.name if F.path else None)
        if not same:
            since = 0
        live = F.path is not None and time.time() - F.path.stat().st_mtime < 3.0
        return jsonify(
            {
                "meta": F.meta,
                "frames": F.frames[since:],
                "since": since,
                "total": len(F.frames),
                "file": F.path.name if F.path else None,
                "path": str(F.path) if F.path else None,
                "live": live,
            }
        )

    import logging

    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    print(
        f"[화면] http://127.0.0.1:{port}  ({'고정: ' + str(fixed) if fixed else '가장 새 판을 따라감'})",
        flush=True,
    )
    app.run("127.0.0.1", port, threaded=True, use_reloader=False)


def port_busy(port):
    import socket

    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex(("127.0.0.1", port)) == 0


def ensure_viewer(port=5070):
    """셀49-16: 화면 프로그램이 안 떠 있으면 따로 된 프로세스로 띄움 (시뮬레이터 서버를 Ctrl+C 로 꺼도 안 꺼짐)"""
    import subprocess
    import sys

    if port_busy(port):
        return False
    flags = 0
    if sys.platform == "win32":
        flags = (
            subprocess.CREATE_NEW_PROCESS_GROUP
            | subprocess.DETACHED_PROCESS
            | subprocess.CREATE_NO_WINDOW
        )
    subprocess.Popen(
        [sys.executable, "-m", "experiments.planning.m5.view_replay", "--port", str(port)],
        cwd=str(ROOT),
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        creationflags=flags,
    )
    for _ in range(30):
        time.sleep(0.2)
        if port_busy(port):
            break
    return True
