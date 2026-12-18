"""위협 구역 판단 모델 (C1.04, L1·L2·L3 위협 구역 엔진 v0.7.6).

구조 (README.md 참고)
  inputs   입력 어댑터(형식 변환) + 세션·순서 규칙 + 입력 품질 판정 → InputFrame
  zones    L1·L2·L3 위협 격자 compute_threat → ThreatGrid, 근거리 피신 안전지대 compute_escape

원칙
  - 운용 중에 시뮬레이터가 주는 적의 실제 위치·각도(GT)를 쓰지 않는다 (팀 규칙 5장 관찰자 원칙).
  - 모델 입력 자료형(inputs/model.py)에는 적의 실제 값을 담을 필드가 없다.
  - 실제 인터페이스가 정해지지 않은 입력 형식은 모두 임의 가정이다. 목록: ASSUMED_FORMATS.md, assumptions.py
"""
__version__ = "0.7.6"
