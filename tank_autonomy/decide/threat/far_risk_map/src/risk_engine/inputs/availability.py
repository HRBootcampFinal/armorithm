"""모드별 아군 필드 가용표. 어느 필드를 어디서 읽고, 어느 필드는 쓰지 않는지 여기서만 정한다.

source
  "info"     시뮬레이터 /info 본문 (sim_adapter.OWN_FIELDS)
  "action"   시뮬레이터가 우리 서버에 보내는 /get_action 요청 본문의 position·turret (아군 것만)
  "derived"  다른 가용 필드로 계산 (예: 위치 변화 → 속도)
  None       쓰지 않음 → Q_NOT_AVAILABLE (값이 메시지에 있어도 읽지 않는다)

근거
  simulation  verification/v3·v6 실측. /info player*가 매 프레임 갱신됨 (위치·속도는 연속 프레임에서 같은 값이 한 번도 없음,
              3개 실행 995프레임). 체력은 피격 시 감소를 확인한 적 없음 (O11 [미확인]) → 쓰지 않음.
  versus      팀 B안 검증 문서 3-4 (2026-12-10, A 담당): /info의 우리 위치·차체 방향은 처음 값에서 멈춤, 체력 100 고정,
              /get_action의 position·turret는 정상 갱신, 차체 방향은 어디서도 제공 안 됨. 우리 로그로는 미검증 (A-15).
"""
from __future__ import annotations

from ..quality import Q

MODES = ("simulation", "versus")
OWN_FIELDS = ("position", "speed", "turret_az", "gun_pitch", "body_az", "body_pitch_roll", "health")
POSE_FIELDS = ("position", "turret_az", "gun_pitch")          # 이것이 모두 OK여야 아군 자세(pose)가 OK

AVAILABILITY = {
    "simulation": {
        "position": ("info", None), "speed": ("info", None), "turret_az": ("info", None), "gun_pitch": ("info", None),
        "body_az": ("info", None), "body_pitch_roll": ("info", None),
        "health": (None, "피격 시 감소 미검증 (O11, M-26). 모든 실측 실행에서 100 고정"),
    },
    "versus": {
        "position": ("action", None), "turret_az": ("action", None), "gun_pitch": ("action", None),
        "speed": ("derived", "/get_action 위치 변화로 계산 (0.01 m 반올림)"),
        "body_az": (None, "어디서도 제공 안 됨 (B안 3-4)"),
        "body_pitch_roll": (None, "/info 값이 처음 값에서 멈춤 (B안 3-4)"),
        "health": (None, "/info 체력 100 고정, 화면에서만 감소 (B안 3-4)"),
    },
}


def source(mode: str | None, fld: str):
    if mode not in AVAILABILITY:
        return None, "입력 모드 미설정 (config input.mode = null)"
    return AVAILABILITY[mode][fld]


def structural_quality(mode: str | None, fld: str) -> Q | None:
    """구조적으로 쓸 수 없으면 Q_NOT_AVAILABLE, 쓸 수 있으면 None (실행 중 판정은 receiver가 한다)."""
    src, _ = source(mode, fld)
    return Q.NOT_AVAILABLE if src is None else None
