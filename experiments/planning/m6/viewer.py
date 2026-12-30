# ============================================================
# 셀50-7: experiments/planning/m6/viewer.py  (M6 실시간 화면 + 다시 보기)
#  - 사용자 (2026-12-29): 라이다 판이 실시간으로 어떻게 장애물을 찾고 기동하는지 M5 시험화면처럼 보고 싶음
#  - experiments/planning/m6/m6_run 이 틱마다 logs/M6/view_<mode>_<시각>.jsonl 에 한 줄씩 씀
#    화면 프로그램(experiments/planning/m6/view)은 따로 떠서 가장 새 판을 따라감. 서버를 꺼도 화면은 남고, 끝난 판은 슬라이더로 다시 봄
#  - 포트 5080 고정 (M5 화면 5070 과 겹치지 않게). 바꾸려면 M6_VIEW_PORT
#  - 한 틱에 싣는 것: 우리 위치·방향·속도·명령·판단, 라이다 점(가장 최근 한 번, 최대 2500점, 0.1 m 단위),
#    지도가 새로 반영됐을 때만 장애물 칸·훑은 칸(300x300 비트), 경로가 바뀌었을 때만 경로
# ============================================================
import base64
import json
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HTML = Path(__file__).with_name("viewer.html")
HTML3D = Path(__file__).with_name("viewer3d.html")
LOG = ROOT / "logs" / "M6"
PORT = 5080
MAX_PTS = 2500


def bits_b64(mask):
    return base64.b64encode(np.packbits(np.asarray(mask, bool).ravel()).tobytes()).decode()


def scan_b64(origin, end, hit, height_fn, max_range=60.0):
    """라이다 한 번 -> 맞은 점 (x, z 0.1 m 단위 uint16) + 종류 (0 땅, 1 장애물 높이 0.5~4 m, 2 그보다 높음) base64"""
    e = np.asarray(end, float)[np.asarray(hit, bool)]
    if not len(e):
        return None
    flat = np.hypot(e[:, 0] - origin[0], e[:, 2] - origin[2])
    e = e[flat <= max_range]
    if not len(e):
        return None
    step = max(1, int(np.ceil(len(e) / MAX_PTS)))
    e = e[::step]
    h = e[:, 1] - height_fn(e[:, 0], e[:, 2])
    kind = np.where(h > 4.0, 2, np.where(h > 0.5, 1, 0)).astype(np.uint8)
    xz = np.clip(np.rint(e[:, [0, 2]] * 10), 0, 3000).astype(np.uint16)
    hh = np.clip(np.rint(h * 20), 0, 255).astype(
        np.uint8
    )  # 셀50-9: 3D 화면용 땅 위 높이 (0.05 m 단위, 12.75 m 까지)
    return {
        "xz": base64.b64encode(xz.tobytes()).decode(),
        "k": base64.b64encode(kind.tobytes()).decode(),
        "h": base64.b64encode(hh.tobytes()).decode(),
        "o": [round(float(origin[0]), 1), round(float(origin[2]), 1)],
    }


def route_list(pts):
    pts = np.asarray(pts)
    out = [[round(float(x), 1), round(float(z), 1)] for x, z in pts[::3]]
    return out + [[round(float(pts[-1][0]), 1), round(float(pts[-1][1]), 1)]]


class Writer:
    def __init__(self, meta, mode, stamp):
        LOG.mkdir(parents=True, exist_ok=True)
        self.path = LOG / f"view_{mode}_{stamp}.jsonl"
        self.f = open(self.path, "w", encoding="utf-8")
        self.f.write(json.dumps({"meta": meta}, ensure_ascii=False) + "\n")
        self.f.flush()
        self.route_id = None

    def push(self, fr, route=None, route_id=None):
        if route is not None and route_id != self.route_id:
            fr["route"] = route_list(route)
            self.route_id = route_id
        self.f.write(json.dumps(fr, ensure_ascii=False) + "\n")
        self.f.flush()

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass


# ---------------- 화면 프로그램 ----------------
class _Follow:
    def __init__(self, fixed=None):
        self.fixed = Path(fixed) if fixed else None
        self.lock = threading.Lock()
        self.path, self.pos, self.meta, self.frames, self.buf = None, 0, None, [], ""

    def _latest(self):
        if self.fixed:
            return self.fixed
        c = list(LOG.glob("view_*.jsonl"))
        return max(c, key=lambda q: q.stat().st_mtime) if c else None

    def poll(self):
        with self.lock:
            p = self._latest()
            if p is None:
                return
            if p != self.path:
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
                elif "t" in x:
                    self.frames.append(x)


def serve(port=PORT, fixed=None):
    from flask import Flask, jsonify, request

    F = _Follow(fixed)
    app = Flask("m6_view")

    @app.route("/")
    def index():
        return HTML.read_text(encoding="utf-8")

    bg = {}

    @app.route("/3d")
    def index3d():
        return HTML3D.read_text(encoding="utf-8")

    @app.route("/terrain.json")
    def terrain():
        """셀50-9: 3D 화면용 땅 높이 151x151 (2 m 간격, [iz][ix], 0.1 m 단위)"""
        if "terrain" not in bg:
            sys.path.insert(0, str(ROOT))
            from tank_autonomy.decide.planning.common.terrain import get_terrain

            g = np.arange(151) * 2.0
            H = get_terrain().heights(*np.meshgrid(g, g))
            bg["terrain"] = {"n": 151, "step": 2.0, "h": np.round(H, 1).tolist()}
        return jsonify(bg["terrain"])

    @app.route("/bg.png")
    def background():
        """땅 높이 그림 (밝을수록 높음, 1 px = 1 m, 위쪽이 z 300)"""
        from flask import Response

        if "png" not in bg:
            import io
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt

            sys.path.insert(0, str(ROOT))
            from tank_autonomy.decide.planning.common.terrain import get_terrain

            H = get_terrain().heights(*np.meshgrid(np.arange(300) + 0.5, np.arange(300) + 0.5))
            buf = io.BytesIO()
            plt.imsave(buf, H[::-1], cmap="gray", format="png")
            bg["png"] = buf.getvalue()
        return Response(bg["png"], mimetype="image/png")

    @app.route("/frames")
    def frames():
        F.poll()
        since = int(request.args.get("since", 0))
        if request.args.get("file") != (F.path.name if F.path else None):
            since = 0
        live = F.path is not None and time.time() - F.path.stat().st_mtime < 3.0
        return jsonify(
            {
                "meta": F.meta,
                "frames": F.frames[since:],
                "since": since,
                "total": len(F.frames),
                "file": F.path.name if F.path else None,
                "live": live,
            }
        )

    import logging

    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    print(
        f"[M6 화면] http://127.0.0.1:{port}  ({'고정: ' + str(fixed) if fixed else '가장 새 판을 따라감'})",
        flush=True,
    )
    app.run("127.0.0.1", port, threaded=True, use_reloader=False)


def port_busy(port):
    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex(("127.0.0.1", port)) == 0


def ensure(port=PORT):
    """화면 프로그램이 안 떠 있으면 따로 된 프로세스로 띄움 (서버를 Ctrl+C 로 꺼도 화면은 남음)"""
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
        [sys.executable, "-m", "experiments.planning.m6.view", "--port", str(port)],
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
