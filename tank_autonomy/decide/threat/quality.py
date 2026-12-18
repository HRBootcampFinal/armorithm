"""입력 품질 코드 (Q_*). v3.1 4.4의 정의를 따르고, 인식 트랙용·모드별 코드를 더했다.

값이 없거나 쓸 수 없는 경우를 세 가지로 나눈다 (docs/입력품질_코드_정의.md):

  Q_MISSING        계약상 **이 모드에서 와야 하는** 필드가 이번 메시지에 없거나 null이다.
                   일시적 고장이다. 다음 메시지에서 돌아올 수 있으므로 기록·보고하고 그동안 판단 보류.
  Q_NOT_AVAILABLE  이 모드·인터페이스에서는 **구조적으로 쓸 수 없는** 필드다. 메시지에 값이 들어 있어도 읽지 않는다.
                   (예: Versus 모드 /info 아군 위치 — 값은 오지만 처음 값에서 멈춤, 체력 — 갱신 미검증)
                   고장이 아니다. 기다려도 오지 않으므로 이 값 없이 판단하거나, 꼭 필요한 판단은 처음부터 보류.
                   어느 필드가 이 상태인지는 inputs/availability.py의 모드별 가용표가 정한다.
  Q_FROZEN         계약상 제공되고 값도 있지만, 실행 중 **갱신이 멈춘 것을 감지**했다. 고장이다.
                   값이 존재해도 정상으로 쓰지 않는다 (감지 규칙: inputs/freeze.py).

나머지 코드는 순서·시간·형식·인식 상태에 관한 것이다.
"""
from enum import Enum


class Q(str, Enum):
    OK = "Q_OK"
    MISSING = "Q_MISSING"              # 이 모드 계약상 와야 하는 필드가 없음 / null (일시 고장)
    NOT_AVAILABLE = "Q_NOT_AVAILABLE"  # 이 모드에서 구조적으로 쓸 수 없는 필드 (값이 있어도 읽지 않음)
    FROZEN = "Q_FROZEN"                # 값은 있으나 갱신이 멈춘 것으로 감지됨 (고장)
    INVALID = "Q_INVALID"              # 형식·자료형·범위 오류
    DUPLICATE = "Q_DUPLICATE"          # 같은 시각 재수신 (세션 규칙 R3)
    OUT_OF_ORDER = "Q_OUT_OF_ORDER"    # 앞선 시각이 늦게 도착 (R4)
    CROSS_EPISODE = "Q_CROSS_EPISODE"  # 이전 에피소드 메시지가 재시작 뒤 도착 (R6, 제안)
    STALE = "Q_STALE"                  # 판단 시각 대비 너무 오래됨
    INIT_PENDING = "Q_INIT_PENDING"    # 에피소드 시작 직후, 필요한 입력이 아직 없음
    LOW_CONF = "Q_LOW_CONF"            # 인식 신뢰도가 설정 하한 미만 (하한 null이면 판정 안 함)
    PREDICTED = "Q_PREDICTED"          # 트랙이 관측이 아니라 예측값 (E14)
    LOST = "Q_LOST"                    # 트랙 소실 (E14)
    NOT_RECEIVED = "Q_NOT_RECEIVED"    # 이번 에피소드에 아직 한 번도 받지 않음


USABLE = {Q.OK, Q.PREDICTED}           # 판단에 값을 쓸 수 있는 상태 (PREDICTED는 표시하고 사용)
FAULTS = {Q.MISSING, Q.FROZEN, Q.INVALID, Q.STALE}          # 고장: 보고 대상
STRUCTURAL = {Q.NOT_AVAILABLE}                              # 구조적 불가: 고장 아님, 보고만 1회
