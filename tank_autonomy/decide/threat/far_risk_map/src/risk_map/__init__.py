"""C1.04 원거리 동적 위험도 지도 (Risk Map) MVP v0.1.

설계: docs/C1.04_원거리_위험도지도_설계_v0.3.md (구조), v0.4 (물리 기반 명중 가능성, E18 파티클 칸 표본).
위협구역 엔진(risk_engine, v0.7.7)은 바꾸지 않고 호출만 한다.

구성
  config      설정 읽기 (config/risk_map_v0.1.json)
  context     엔진 설정(1 m)·LONGDIST2 지형·장애물·프레임 만들기
  zone_cache  적 위치 앵커별 엔진 결과 캐시 + 포구 각도 판정 → 칸별 등급 하한/상한
  hit_model   명중 가능성 점수 (교체 가능: physics_v1 / constant / 외부 'module:Class')
  score       위협 점수 Z, 결합 r = Z·H, 시점 통합
  e18         E18 메시지 → 시점별 대표 표본 (파티클 칸 분포 / 가우시안 대체)
  engine      RiskMapEngine.update() → RiskMapResult (최종 2차원 지도 1장)
  export      경로팀 전달 메시지 (규격 c104.risk_map/1 초안) 인코딩·디코딩
  synthetic   합성 시나리오 (적 진실 경로, 관측, E18 생성)
"""
__version__ = "0.1"
