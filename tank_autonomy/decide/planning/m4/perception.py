# ============================================================
# 셀44-2: tank_autonomy/decide/planning/m4/perception.py  (인식팀 연결 자리: 발견한 적의 위치와 포신)
#  - 실제로는 인식팀이 카메라 이미지에서 적 전차의 위치와 포신 방향(좌우)·각도(위아래)를 줌
#  - 시뮬레이터 시험에서만 적 서버 값을 바꿔 넣음: experiments/planning/truth/enemy_state.py (관찰자 원칙)
#  - 판단 코드(evade.py)는 Observation 만 받음 -> 나중에 인식팀 출력으로 바꿔 끼울 때 판단 코드는 안 고침
#  - 발견하기 전에는 Observation 이 없음 (적 위치를 모른다는 M4 요구를 코드 구조로 지킴)
# ============================================================
from dataclasses import dataclass


@dataclass(frozen=True)
class Observation:
    x: float  # 적 위치
    z: float
    yaw: float  # 포신 좌우 방향 (0° = +z 북쪽, 시계방향)
    pitch: float  # 포신 위아래 각도 (땅 기준)
    body: float = None  # 차체 방향 (셀44-15: 포신과 차체 방향이 다를 수 있음). None = 모름
