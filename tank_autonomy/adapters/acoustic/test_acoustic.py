"""IF-04 수신 시험 (IRS-04-001~006, IDD 6.4). 실제 HTTP로 요청을 보낸다."""

import json
import urllib.error
import urllib.request

import pytest

from common.msgs.acoustic import SensorHeartbeat, ShotReport
from tank_autonomy.adapters.acoustic.receiver import AcousticReceiver, ShotOutcome
from tank_autonomy.adapters.acoustic.server import AcousticServer


def _receiver() -> AcousticReceiver:
    return AcousticReceiver(min_confidence=0.6, heartbeat_timeout_s=3.0)


def _shot(seq: int, elapsed_ms: float = 0.0, confidence: float = 0.9, sensor: str = "s1"):
    return ShotReport(sensor_id=sensor, seq=seq, elapsed_ms=elapsed_ms, confidence=confidence)


def _hb(seq: int, rtt_ms: float | None = None, sensor: str = "s1"):
    return SensorHeartbeat(sensor_id=sensor, seq=seq, t_sensor_ms=1234.5, rtt_ms=rtt_ms)


def test_shot_time_subtracts_elapsed_and_half_rtt():
    r = _receiver()
    r.on_heartbeat(_hb(0, rtt_ms=40.0), t_recv=99.0)
    result = r.on_shot(_shot(0, elapsed_ms=150.0), t_recv=100.0)
    assert result.outcome is ShotOutcome.ACCEPTED
    assert result.event.t_shot == pytest.approx(100.0 - 0.150 - 0.020)


def test_shot_time_before_any_heartbeat_assumes_zero_delay():
    result = _receiver().on_shot(_shot(0, elapsed_ms=200.0), t_recv=10.0)
    assert result.event.t_shot == pytest.approx(9.8)


def test_same_seq_twice_is_processed_once():
    r = _receiver()
    assert r.on_shot(_shot(5), 1.0).outcome is ShotOutcome.ACCEPTED
    assert r.on_shot(_shot(5), 1.1).outcome is ShotOutcome.DUPLICATE


def test_seq_going_down_means_sensor_restart():
    r = _receiver()
    r.on_shot(_shot(7), 1.0)
    assert r.on_shot(_shot(0), 2.0).outcome is ShotOutcome.ACCEPTED
    assert r.on_shot(_shot(0), 2.1).outcome is ShotOutcome.DUPLICATE


def test_sensors_count_seq_separately():
    r = _receiver()
    r.on_shot(_shot(0, sensor="laptop"), 1.0)
    assert r.on_shot(_shot(0, sensor="phone"), 1.0).outcome is ShotOutcome.ACCEPTED


def test_low_confidence_shot_is_kept_out_of_estimation():
    result = _receiver().on_shot(_shot(0, confidence=0.3), 1.0)
    assert result.outcome is ShotOutcome.LOW_CONFIDENCE


def test_link_follows_heartbeat_timeout():
    r = _receiver()
    assert r.link(0.0) == "down"
    r.on_heartbeat(_hb(0), t_recv=10.0)
    assert r.link(12.9) == "up"
    assert r.link(13.0) == "down"


class FakeClock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def server():
    shots, records = [], []
    clock = FakeClock()
    srv = AcousticServer(
        _receiver(), "127.0.0.1", 0, on_shot=shots.append, on_record=records.append, clock=clock
    )
    srv.start()
    yield srv, shots, records, clock
    srv.stop()


def _post(srv: AcousticServer, path: str, body: bytes) -> tuple[int, dict]:
    req = urllib.request.Request(
        f"http://127.0.0.1:{srv.port}{path}",
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def _json(**kw) -> bytes:
    return json.dumps(kw).encode()


def test_http_shot_reaches_estimator_callback(server):
    srv, shots, records, _ = server
    code, body = _post(
        srv, "/acoustic/shot", _json(sensor_id="s1", seq=0, elapsed_ms=100, confidence=0.9)
    )
    assert (code, body) == (200, {"status": "OK"})
    assert [s.t_shot for s in shots] == [pytest.approx(99.9)]
    assert len(records) == 1


def test_http_low_confidence_is_recorded_not_forwarded(server):
    srv, shots, records, _ = server
    _post(srv, "/acoustic/shot", _json(sensor_id="s1", seq=0, elapsed_ms=0, confidence=0.1))
    assert shots == []
    assert records[0].outcome is ShotOutcome.LOW_CONFIDENCE


def test_http_heartbeat_echoes_sensor_time_and_raises_link(server):
    srv, _, _, clock = server
    assert srv.link() == "down"
    code, body = _post(
        srv, "/acoustic/heartbeat", _json(sensor_id="s1", seq=0, t_sensor_ms=777.0, rtt_ms=None)
    )
    assert (code, body) == (200, {"status": "OK", "echo_t_sensor_ms": 777.0})
    assert srv.link() == "up"
    clock.t += 3.0
    assert srv.link() == "down"


@pytest.mark.parametrize(
    "body",
    [
        b"not json",
        _json(sensor_id="s1", seq=0, elapsed_ms=10),  # confidence 없음
        _json(sensor_id="s1", seq=-1, elapsed_ms=10, confidence=0.9),
        _json(sensor_id="s1", seq=0, elapsed_ms=10, confidence=1.5),
        _json(sensor_id="s1", seq=0, elapsed_ms=10, confidence=0.9, truth=1),  # 모르는 필드
    ],
)
def test_http_malformed_shot_gets_400_and_server_keeps_running(server, body):
    srv, shots, _, _ = server
    code, payload = _post(srv, "/acoustic/shot", body)
    assert code == 400 and payload["status"] == "ERROR"
    assert shots == []
    ok, _ = _post(srv, "/acoustic/shot", _json(sensor_id="s1", seq=0, elapsed_ms=0, confidence=0.9))
    assert ok == 200


def test_http_unknown_path_is_404(server):
    srv, _, _, _ = server
    code, _ = _post(srv, "/acoustic/truth", b"{}")
    assert code == 404
