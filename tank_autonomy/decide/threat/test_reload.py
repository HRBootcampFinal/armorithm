"""적 장전 상태 추정 시험 (SRS-1-THR-008, SDD 5.1.4)."""

import pytest
from pydantic import ValidationError

from common.msgs.acoustic import EnemyReload, ShotEvent
from tank_autonomy.decide.threat.reload import ReloadEstimator

# 장전 6초 − 여유 1초 − 명령 주기 0.6초: 발사 4.4초 뒤 장전 완료로 본다
READY_AFTER = 4.4


def _est() -> ReloadEstimator:
    return ReloadEstimator(reload_s=6.0, margin_s=1.0, cmd_period_s=0.6)


def _shot(t: float, confidence: float = 0.9) -> ShotEvent:
    return ShotEvent(t_shot=t, confidence=confidence, sensor_id="s1")


def test_no_shot_yet_is_unknown():
    assert _est().estimate(50.0, "up") == EnemyReload(state="unknown", sensor_link="up")


def test_loading_counts_down_then_ready():
    est = _est()
    est.on_shot(_shot(100.0, confidence=0.8))
    loading = est.estimate(101.0, "up")
    assert loading.state == "loading"
    assert loading.remaining_s == pytest.approx(READY_AFTER - 1.0)
    assert loading.last_shot_confidence == 0.8
    assert est.estimate(100.0 + READY_AFTER, "up").state == "ready"


@pytest.mark.parametrize("link", ["down", "none"])
def test_without_live_sensor_is_unknown(link):
    est = _est()
    est.on_shot(_shot(100.0))
    assert est.estimate(101.0, link) == EnemyReload(state="unknown", sensor_link=link)


def test_sim_restart_or_pause_forgets_last_shot():
    est = _est()
    est.on_shot(_shot(100.0))
    est.reset()
    assert est.estimate(101.0, "up").state == "unknown"


def test_late_report_of_earlier_shot_does_not_rewind():
    est = _est()
    est.on_shot(_shot(110.0))
    est.on_shot(_shot(109.98))  # 두 번째 센서가 같은 발사를 늦게 보냄
    assert est.estimate(111.0, "up").remaining_s == pytest.approx(READY_AFTER - 1.0)


def test_new_shot_restarts_countdown():
    est = _est()
    est.on_shot(_shot(100.0))
    est.on_shot(_shot(106.5))
    assert est.estimate(107.0, "up").remaining_s == pytest.approx(READY_AFTER - 0.5)


@pytest.mark.parametrize(
    "fields",
    [
        {"state": "loading", "sensor_link": "up"},  # 남은 시간 없음
        {"state": "ready", "remaining_s": 1.0, "sensor_link": "up"},
        {"state": "ready", "sensor_link": "down"},  # 센서 없이 장전 완료 추정 불가
    ],
)
def test_enemy_reload_rejects_contradictory_states(fields):
    with pytest.raises(ValidationError):
        EnemyReload(**fields)
