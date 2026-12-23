"""실시간 연동: 시뮬레이터 → 가상 인식(FakePerception) → 실제 E18(EnemyTracker) → 위험도 지도(risk_map).

  sight.py       시야 판정: 지형·장애물 가시선 + 포탑 카메라 수평 시야각
  e18_source.py  예측팀 EnemyTracker(파티클 필터) 원본 호출
  session.py     /info 한 건마다 가상 인식·추적, 별도 스레드에서 최신 상태로 지도 계산
  relay.py       시뮬레이터 요청을 원래 서버로 그대로 전달하며 내용을 복사해 읽는 중계 + 화면용 HTTP
적 정답값은 가상 인식 안에서만 쓴다. 지도 엔진과 E18에는 잡음이 섞인 관측만 들어간다.
"""
