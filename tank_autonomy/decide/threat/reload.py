"""C1.04 적 장전 상태 추정 (SRS-1-THR-008, SDD 5.1.4).

확실하지 않으면 적이 장전된 것으로 본다(D-09, D-12): 발사 기록이 없거나, 센서가 끊기거나,
시뮬레이터가 다시 시작하거나 일시 정지되면 불명(unknown)이다.
"""

from __future__ import annotations

from dataclasses import dataclass

from common.msgs.acoustic import EnemyReload, SensorLink, ShotEvent


@dataclass
class ReloadEstimator:
    reload_s: float  # 장전 시간 TBD-17 (실측 약 6.0초)
    margin_s: float  # 여유 시간 TBD-54
    cmd_period_s: float  # 명령 주기 오차: 실측 /get_action 주기 한 번
    _last: ShotEvent | None = None

    def on_shot(self, event: ShotEvent) -> None:
        # 센서 여러 대가 같은 발사를 들으면 늦게 도착한 쪽이 앞선 시각일 수 있다: 가장 늦은 발사만 남긴다
        if self._last is None or event.t_shot > self._last.t_shot:
            self._last = event

    def reset(self) -> None:
        """시뮬레이터 Restart·일시 정지. 단조 시계는 멈추지 않으므로 지난 발사를 버린다."""
        self._last = None

    def estimate(self, t_now: float, link: SensorLink) -> EnemyReload:
        if link != "up" or self._last is None:
            return EnemyReload(state="unknown", sensor_link=link)
        ready_at = self._last.t_shot + self.reload_s - self.margin_s - self.cmd_period_s
        confidence = self._last.confidence
        if t_now < ready_at:
            return EnemyReload(
                state="loading",
                remaining_s=ready_at - t_now,
                last_shot_confidence=confidence,
                sensor_link=link,
            )
        return EnemyReload(state="ready", last_shot_confidence=confidence, sensor_link=link)
