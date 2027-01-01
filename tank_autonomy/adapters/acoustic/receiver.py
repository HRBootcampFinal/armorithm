"""C1.09 음향 센서 연동의 판단 부분 (IDD 6.4, SDD 5.1.9). HTTP와 시계는 server.py가 맡는다.

모든 시각은 CSCI-1 단조 시계(초)다. 센서 시계와는 맞추지 않는다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from common.msgs.acoustic import (
    HeartbeatAck,
    SensorHeartbeat,
    SensorLink,
    ShotEvent,
    ShotReport,
)


class ShotOutcome(Enum):
    ACCEPTED = "accepted"
    DUPLICATE = "duplicate"
    LOW_CONFIDENCE = "low_confidence"  # 기록만 하고 장전 추정에 넘기지 않는다


@dataclass(frozen=True)
class ShotResult:
    outcome: ShotOutcome
    event: ShotEvent  # 버린 사건도 기록용으로 발사 시각을 계산해 둔다


@dataclass
class _Sensor:
    last_shot_seq: int | None = None
    last_hb_at: float | None = None
    rtt_ms: float = 0.0  # 하트비트를 받기 전에는 0으로 본다


@dataclass
class AcousticReceiver:
    min_confidence: float  # TBD-55
    heartbeat_timeout_s: float  # TBD-56
    _sensors: dict[str, _Sensor] = field(default_factory=dict)

    def on_shot(self, report: ShotReport, t_recv: float) -> ShotResult:
        s = self._sensors.setdefault(report.sensor_id, _Sensor())
        event = ShotEvent(
            t_shot=t_recv - report.elapsed_ms / 1000 - s.rtt_ms / 2000,
            confidence=report.confidence,
            sensor_id=report.sensor_id,
        )
        if report.seq == s.last_shot_seq:
            return ShotResult(ShotOutcome.DUPLICATE, event)
        s.last_shot_seq = report.seq  # 순번이 작아졌으면 센서 재시작으로 보고 새로 센다
        if report.confidence < self.min_confidence:
            return ShotResult(ShotOutcome.LOW_CONFIDENCE, event)
        return ShotResult(ShotOutcome.ACCEPTED, event)

    def on_heartbeat(self, hb: SensorHeartbeat, t_recv: float) -> HeartbeatAck:
        s = self._sensors.setdefault(hb.sensor_id, _Sensor())
        s.last_hb_at = t_recv
        if hb.rtt_ms is not None:
            s.rtt_ms = hb.rtt_ms
        return HeartbeatAck(echo_t_sensor_ms=hb.t_sensor_ms)

    def link(self, t_now: float) -> SensorLink:
        """센서 하나라도 TBD-56초 안에 하트비트를 보냈으면 up. 아무 센서도 없었으면 down."""
        alive = any(
            s.last_hb_at is not None and t_now - s.last_hb_at < self.heartbeat_timeout_s
            for s in self._sensors.values()
        )
        return "up" if alive else "down"
