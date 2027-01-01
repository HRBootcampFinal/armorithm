"""IF-04 HTTP 서버 (IDD 6장). 실행 단위 T8: IF-01 서버와 다른 스레드·포트에서 돈다(SDD 5.1.9).

요청 본문 검사는 여기서 끝낸다. 형식이 틀리면 HTTP 400을 돌려주고, 수신 로직(receiver)은 검사된 메시지만 받는다.
"""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pydantic import BaseModel, ValidationError

from common.msgs.acoustic import SensorHeartbeat, ShotEvent, ShotReport
from tank_autonomy.adapters.acoustic.receiver import (
    AcousticReceiver,
    ShotOutcome,
    ShotResult,
)

MAX_BODY_BYTES = 4096


class AcousticServer:
    """센서 요청을 받아 receiver에 넘기고, 받아들인 발사 사건을 on_shot으로, 모든 결과를 on_record로 보낸다.

    콜백은 T8 스레드에서 불린다. 받는 쪽은 "가장 최근 값" 버퍼나 기록 큐에 넣기만 해야 한다(D-04).
    """

    def __init__(
        self,
        receiver: AcousticReceiver,
        host: str,
        port: int,
        on_shot: Callable[[ShotEvent], None],
        on_record: Callable[[ShotResult], None] = lambda _r: None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.receiver = receiver
        self._lock = threading.Lock()  # 요청마다 스레드가 따로 돌므로 receiver 상태를 지킨다
        self._clock = clock
        self._on_shot, self._on_record = on_shot, on_record
        self._httpd = ThreadingHTTPServer((host, port), _handler_for(self))
        self._httpd.daemon_threads = True
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        return self._httpd.server_address[1]

    def link(self) -> str:
        with self._lock:
            return self.receiver.link(self._clock())

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._httpd.serve_forever, name="T8-acoustic", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()

    def _handle(self, path: str, body: bytes) -> tuple[int, dict]:
        t_recv = self._clock()  # 본문 검사 전에 잰다: 검사 시간도 전송 지연에 넣지 않는다
        route: dict[str, type[BaseModel]] = {
            "/acoustic/shot": ShotReport,
            "/acoustic/heartbeat": SensorHeartbeat,
        }
        model = route.get(path)
        if model is None:
            return 404, _error("unknown path")
        try:
            msg = model.model_validate_json(body)
        except ValidationError as e:
            return 400, _error(e.errors(include_url=False)[0]["msg"])
        with self._lock:
            if isinstance(msg, SensorHeartbeat):
                return 200, self.receiver.on_heartbeat(msg, t_recv).model_dump()
            result = self.receiver.on_shot(msg, t_recv)
        self._on_record(result)
        if result.outcome is ShotOutcome.ACCEPTED:
            self._on_shot(result.event)
        return 200, {"status": "OK"}


def _error(message: str) -> dict:
    return {"status": "ERROR", "message": message}


def _handler_for(server: AcousticServer) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length_header = self.headers.get("Content-Length") or "0"
            length = int(length_header) if length_header.isdigit() else -1
            if not 0 <= length <= MAX_BODY_BYTES:
                code, payload = 400, _error("bad Content-Length")
            else:
                code, payload = server._handle(self.path, self.rfile.read(length))
            data = json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format: str, *args: object) -> None:
            pass  # 기록은 on_record가 맡는다

    return Handler
