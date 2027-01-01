"""IF-04 음향 센서 메시지와 M01 적 장전 상태 (IDD 6장, 4.3 M01 enemy_reload)."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


class _Msg(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class ShotReport(_Msg):
    """S01 발사 사건: 센서 → 전차 POST /acoustic/shot (IDD 6.2)."""

    sensor_id: str = Field(min_length=1)
    seq: int = Field(ge=0)  # 센서가 다시 시작하면 0부터 새로 센다
    elapsed_ms: float = Field(ge=0)  # 소리 시작부터 전송 직전까지
    confidence: float = Field(ge=0, le=1)  # 포성 원본과의 정규화 상호상관 최댓값


class SensorHeartbeat(_Msg):
    """S02 센서 하트비트: 센서 → 전차 POST /acoustic/heartbeat (IDD 6.3)."""

    sensor_id: str = Field(min_length=1)
    seq: int = Field(ge=0)
    t_sensor_ms: float  # 센서 단조 시계
    rtt_ms: float | None = Field(default=None, ge=0)  # 직전 하트비트 왕복 시간, 처음엔 null


class HeartbeatAck(_Msg):
    status: Literal["OK"] = "OK"
    echo_t_sensor_ms: float


class ShotEvent(_Msg):
    """적 발사 사건: C1.09 → C1.04, C1.08 (SDD 4.3.2). CSCI-1 내부 데이터라 IF-02로 보내지 않는다."""

    t_shot: float  # 발사 추정 시각(CSCI-1 단조 시계, 초)
    confidence: float = Field(ge=0, le=1)
    sensor_id: str


ReloadState = Literal["loading", "ready", "unknown"]
SensorLink = Literal["up", "down", "none"]


class EnemyReload(_Msg):
    """M01 enemy_reload (IDD 4.3, SDD 5.1.4).

    loading 장전 중, ready 장전 완료 추정, unknown 불명. ready·unknown 이면 적이 장전된 것으로 본다.
    sensor_link none 은 음향 센서를 쓰지 않는 설정이다.
    """

    state: ReloadState
    remaining_s: float | None = Field(default=None, ge=0)
    last_shot_confidence: float | None = Field(default=None, ge=0, le=1)
    sensor_link: SensorLink

    @model_validator(mode="after")
    def _remaining_only_while_loading(self) -> EnemyReload:
        if (self.state == "loading") != (self.remaining_s is not None):
            raise ValueError("remaining_s 는 state 가 loading 일 때만 값이 있다")
        if self.sensor_link != "up" and self.state != "unknown":
            raise ValueError("센서가 연결되어 있지 않으면 state 는 unknown 이다")
        return self
