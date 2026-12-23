"""평가(정답) 패키지. 위험 판단 엔진(risk_engine)과 물리적으로 분리한다.

- ground_truth: /info의 적 실제 값(GT)을 정답 자료로 꺼낸다. GT를 읽는 유일한 곳.
- fake_perception: 인식팀 값이 오기 전, GT에 잡음을 섞어 '가짜 인식 결과'를 만든다 (synthetic 표시).
- criteria: 원거리·근거리 성공/실패/판정 보류 기준. 모델 출력이 아니라 GT와 시뮬레이터 사건으로만 판정한다 (순환 검증 금지).
- los: 평가용 가시선. 엔진의 L3 코드와 따로 작성한 독립 구현이다.
- dataset: 로그 → data/model_input(GT 제거) + data/eval(GT) 두 폴더로 나눠 저장.
risk_engine은 이 패키지를 import하지 않는다 (tests/test_gt_separation.py).
"""
