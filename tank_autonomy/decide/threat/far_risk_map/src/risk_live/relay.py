"""중계 서버와 화면 서버 (표준 라이브러리만 사용).

Relay: 시뮬레이터 요청(5000 아군, 5100 적)을 원래 서버로 그대로 전달하고 응답도 그대로 돌려준다. 본문은 복사해 tap에 넘긴다.
  tap에서 오류가 나도 시뮬레이터 응답에는 영향을 주지 않는다.
Dash: /            화면
      /state?seq=N 화면용 상태 (지도 배열은 seq가 바뀔 때만)
      /risk_map    경로팀 메시지 c104.risk_map/1 (아직 없으면 503)
"""
from __future__ import annotations

import http.client
import json
import os
import socket
import sys
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable
from urllib.parse import parse_qs, urlparse

STOP = {"moveWS": {"command": "STOP", "weight": 1.0}, "moveAD": {"command": "", "weight": 0.0},
        "turretQE": {"command": "", "weight": 0.0}, "turretRF": {"command": "", "weight": 0.0}, "fire": False}
FALLBACK = {"/get_action": STOP, "/info": {"status": "success", "message": "", "control": ""}, "/detect": []}
HOP = {"connection", "keep-alive", "transfer-encoding", "content-length", "server", "date"}


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False          # Windows에서는 True면 이미 쓰는 포트에도 겹쳐 열린다


def port_in_use(port: int, host: str = "127.0.0.1") -> bool:
    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex((host, port)) == 0


class _Base(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def reply(self, code: int, body: bytes, ctype="application/json; charset=utf-8", extra=()):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        for k, v in extra:
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def make_relay(port: int, upstream_port: int, tap: Callable, host: str = "127.0.0.1", edit_req: Callable = None,
               edit_resp: Callable = None) -> _Server:
    """edit_req(path, 본문) → 원래 서버로 보낼 본문, edit_resp(path, 본문, 응답) → 시뮬레이터로 보낼 응답 (오류면 원본 사용).
    tap(path, 요청 본문 bytes)는 원래 서버 응답을 돌려준 뒤 호출한다 (시뮬레이터를 기다리게 하지 않음)."""
    state = {"down": False}

    class H(_Base):
        def _do(self):
            n = int(self.headers.get("Content-Length") or 0)
            data = self.rfile.read(n) if n else b""
            path = urlparse(self.path).path
            sent = data
            if edit_req and n:
                try:
                    sent = edit_req(path, data)
                except Exception:  # noqa: BLE001
                    traceback.print_exc()
            try:
                c = http.client.HTTPConnection("127.0.0.1", upstream_port, timeout=3.0)
                hd = {k: v for k, v in self.headers.items() if k.lower() not in HOP and k.lower() != "host"}
                c.request(self.command, self.path, body=sent if n else None, headers=hd)
                r = c.getresponse()
                body = r.read()
                extra = [(k, v) for k, v in r.getheaders() if k.lower() not in HOP and k.lower() != "content-type"]
                code, ctype = r.status, r.getheader("Content-Type", "application/json")
                c.close()
                state["down"] = False
            except OSError as e:
                if not state["down"]:
                    print(f"[중계 {port}] 원래 서버({upstream_port})가 응답하지 않음: {e}", flush=True)
                state["down"] = True
                extra, ctype = [], "application/json; charset=utf-8"
                if path in FALLBACK:                    # 조종은 정지로, 상태 수신은 계속
                    code, body = 200, json.dumps(FALLBACK[path]).encode()
                else:
                    code, body = 502, b'{"error": "upstream unavailable"}'
            if edit_resp and code == 200:
                try:
                    body = edit_resp(path, data, body)
                except Exception:  # noqa: BLE001
                    traceback.print_exc()
            try:
                self.reply(code, body, ctype, extra)
            except OSError:
                pass
            try:
                tap(path, data)
            except Exception:  # noqa: BLE001
                traceback.print_exc()

        do_GET = do_POST = _do

    return _serve(_Server((host, port), H))


def make_dash(port: int, session, host: str = "127.0.0.1") -> _Server:
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html"), encoding="utf-8") as f:
        page = f.read().replace("__OCC__", session_occupied(session)).encode("utf-8")

    class H(_Base):
        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                return self.reply(200, page, "text/html; charset=utf-8")
            if u.path == "/state":
                try:
                    seq = int(parse_qs(u.query).get("seq", ["-1"])[0])
                except ValueError:
                    seq = -1
                return self.reply(200, json.dumps(session.state(seq), ensure_ascii=False, default=float).encode("utf-8"),
                                  extra=[("Cache-Control", "no-store")])
            if u.path == "/risk_map":
                m = session.latest_msg
                return self.reply(200, m.encode("utf-8")) if m else self.reply(503, b'{"error": "no map yet"}')
            return self.reply(404, b"{}")

    return _serve(_Server((host, port), H))


def session_occupied(session) -> str:
    import base64

    import numpy as np
    return base64.b64encode(np.packbits(np.asarray(session.eng.ctx.occupied, bool)).tobytes()).decode("ascii")


def _serve(srv: _Server) -> _Server:
    threading.Thread(target=srv.serve_forever, daemon=True, name=f"http-{srv.server_address[1]}").start()
    return srv


def parse_json(data: bytes):
    try:
        return json.loads(data)
    except ValueError:
        return None


def attach(session, player_port: int, enemy_port: int, up_player: int, up_enemy: int, pilot=None) -> list:
    """시뮬레이터 요청 → 세션 연결. pilot(drive.Pilot)이 있으면 Versus 주행 보정과 아군 자동 순찰을 한다."""
    def side_resp(side):
        return None if pilot is None else (
            lambda path, data, body: pilot.on_response(side, data, body) if path == "/get_action" else body)

    def req(path, data):
        return pilot.edit_info(data) if pilot is not None and path == "/info" else data

    def on_player(path, data):
        if path == "/info":
            session.on_info(parse_json(data))
        elif path == "/get_action":
            session.on_action("player", parse_json(data))
        elif path == "/update_obstacle":
            session.on_obstacles(parse_json(data))
        elif path == "/init":
            session.on_init()

    def on_enemy(path, data):
        if path == "/get_action":
            session.on_action("enemy", parse_json(data))

    return [make_relay(player_port, up_player, on_player, edit_req=req, edit_resp=side_resp("player")),
            make_relay(enemy_port, up_enemy, on_enemy, edit_resp=side_resp("enemy"))]


if sys.platform == "win32":
    sys.setswitchinterval(0.002)      # 지도 계산 중에도 시뮬레이터 응답이 밀리지 않게
