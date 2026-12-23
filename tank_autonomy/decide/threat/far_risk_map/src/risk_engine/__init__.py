"""C1.04 위험 판단 엔진.

구조 (README.md 참고)
  risk_engine.inputs     입력 어댑터(형식 변환) + 세션·순서 규칙 + 입력 품질 판정 → InputFrame
  risk_engine.zones      L1·L2·L3 위협 격자 (수요일 단계, 아직 비어 있음)
  risk_engine.scenarios  시나리오별 판단 (목요일 단계, 아직 비어 있음)

원칙
  - 이 패키지는 evaluation(정답·GT) 패키지를 import하지 않는다. tests/test_gt_separation.py가 검사한다.
  - 모델 입력 자료형(inputs/model.py)에는 적의 실제 값(GT)을 담을 필드가 없다.
  - 실제 인터페이스가 정해지지 않은 입력 형식은 모두 임의 가정이다. 목록: ASSUMED_FORMATS.md, assumptions.py
"""
__version__ = "0.1.0"
