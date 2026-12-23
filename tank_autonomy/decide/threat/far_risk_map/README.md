# 원거리 위험도 지도 (F5)

LONGDIST2 맵 전체를 1 m × 1 m 칸 90,000개로 나눠 칸마다 0~1 위험도를 준다. 최적 경로 계획에서 쓴다.
적이 보이면 관측값을, 안 보이면 적 이동 예측(E18)을 쓴다.
개발·시험 환경: Tank Challenge 시뮬레이터 (Windows)

## 구성

| 폴더·파일 | 내용 |
| --- | --- |
| `src/risk_engine/` | 위협 구역 판단 모델 v0.7.7 |
| `src/risk_map/` | 원거리 위험도 지도 엔진 |
| `src/risk_live/` | 실시간 연동, 화면, 아군 자동 순찰 |
| `src/evaluation/` | 가상 인식과 시야 판정 |
| `scripts/` | 실행·재생·시각화 스크립트 |
| `config/` | 설정값과 근거 |
| `tests/` | 시험 |
| `attachments/` | 예측팀 E18, 팀 적 서버 원본 (수정하지 않음) |
| `verification/` | 실행·시험에 필요한 지형 높이, 주행 기록, 인계본 해시 |
| `docs/` | 지도 엔진 설명, 실시간 연동 설명 |
| `read_risk_map.py` | 경로 계획에서 지도를 읽는 예제 |

## 설치 (Windows)

uv 설치는 [저장소 README](../../../../README.md)를 따른다. 필요한 패키지는 실행할 때 `requirements.txt`에서 받으므로 따로 설치하지 않는다.
아래 명령은 모두 이 폴더(`tank_autonomy/decide/threat/far_risk_map`)에서 실행한다.

## 실행

```powershell
uv run --with-requirements requirements.txt python read_risk_map.py                                # 저장된 예시 지도 읽기
uv run --with-requirements requirements.txt python scripts/run_risk_map_live.py                    # 실시간 연동 (시뮬레이터 필요)
uv run --with-requirements requirements.txt python read_risk_map.py http://127.0.0.1:5050/risk_map # 실행 중인 최신 지도 받기
uv run --with-requirements requirements.txt python -m unittest discover -s tests                   # 시험
```

- 시뮬레이터 설정: Mode Versus, Blue Url `http://127.0.0.1:5000`, Red Url `http://127.0.0.1:5100`, Log Mode 켜기, 맵 LONGDIST2.
- 화면: http://127.0.0.1:5050
- 시뮬레이터 없이 시험: 연동 프로그램을 켠 뒤 다른 창에서 `scripts/play_fake_versus.py`를 실행한다.
- 아군은 기본으로 자동 순찰한다. 직접 조종하려면 `--own manual`을 붙인다. 이때 아군 `/get_action` 응답은 5001번 서버의 것을 그대로 전달한다.

## 설정

- 지도: `config/risk_map_v0.1.json`
- 위협 구역 판단 모델: `config/risk_engine_v0.7.7.json`

## 데이터

`results/risk_map/cache/`에 앵커 1,211개를 미리 계산한 값이 있어 처음 실행부터 바로 쓴다.
엔진이나 설정을 바꾸면 다시 만들어야 한다: `scripts/build_risk_map_cache.py`
그 밖의 실행 결과(`results/`)는 git에 올리지 않는다.

## 받는 데이터 (`c104.risk_map/1`, 초안)

| 항목 | 내용 |
| --- | --- |
| `risk` | 칸별 위험도. uint8, 255로 나누면 0~1. base64. `risk[int(z)][int(x)]` 순서 |
| `masks.occupied` | 장애물 칸 (통행 불가). risk와 별개 |
| `masks.hold` | 등급이 확실하지 않아 높은 쪽으로 계산한 칸 |
| `t`, `valid_until` | 계산 시각과 유효 시각 (t + 1.5초, 시뮬레이터 시각) |
| `status` | `OK` / `LOST_PRIOR` (완전히 놓침, 가능한 위치 평균) / `NO_KNOWN_THREAT` (아직 못 봄) |
| `degraded` | 빠진 입력 표시. 예: `ENEMY_OUTSIDE_ANCHORS` |
| `basis` | 계산 근거 (아군 위치, 포신 방향 처리, E18 시각, 명중 모델) |

## 주의

1. 확률이 아니라 상대 점수다. 명중 가능성은 실측 보정 전이다.
2. `NO_KNOWN_THREAT`의 0은 안전하다는 뜻이 아니다.
3. 적이 안 보이면 포신이 아군을 향한다고 가정한다. 아군이 움직이면 지도도 바뀌므로 계속 새로 받아야 한다.
4. 앞으로 10초의 예측을 한 장에 합친다. 시간별 지도는 주지 않는다.
5. 집 위치는 실행마다 몇 m 달라질 수 있다. 지도는 저장된 위치를 쓴다.
6. 경로 결정과 비용 변환은 경로 계획(F7)에서 한다.
7. 진행 중인 시뮬레이터에 붙는 경우의 차체 방향 보정은 시험 코드로만 확인했고, 시뮬레이터에서는 아직 확인하지 않았다.
