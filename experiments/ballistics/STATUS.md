# 탄도 실험 세션 진행 상황

마지막 갱신: 2027-01-01 (적 기동 예측, 리드 계산 추가). 실험 결과 자체는 [results.md](results.md)에 있고, 이 문서는 한 일과 남은 일만 정리한다.

## 1. 한 일

### 1.1 탄도 상수 식별 실험 (설계서 [trajectory_constants_experiment.md](trajectory_constants_experiment.md))

전체 277발을 쐈다. 결과 문서는 [results.md](results.md), 공유 보고서는 https://claude.ai/artifact/PVydGEiXNdekjjQimBKx6T 이다.

| 실험 | 내용 | 상태 |
|---|---|---|
| E0 반복성 | 같은 조건 10발. 결정적이다(착탄 차이 1e-5 m) | 완료 |
| E1 고각 스윕 | 고각 -4.1–10°, 방위 5개. 38발 | 완료 |
| E2 발사 지연 | 체공 시간에서 역산. 약 0.01 s | 완료 |
| E3 이동 사격 | 7.7 / 13.3 / 19.6 m/s. lag 0.038 s | 완료 |
| E3b 이동 사격 독립 검증 | 10.5 / 16.5 m/s, 새 방향. 최대 오차 0.30 m | 완료 |
| E4 경사 | 포탑 각도 정의(가설 D)를 찾음 | 완료 |
| E4b 경사 독립 검증 | 새 6지점, 36발. 최대 오차 0.31 m | 완료 |
| E5 고도차 | 전용 실험 없이 E4·E4b의 고도차 -3.5–+15.5 m로 대신함 | 대체 |
| E1W 벽 착탄 | 설계서의 선택 항목. 영향이 작아 생략 | 안 함 |
| 히트박스 (HB·HB2·HB3) | 137발. 정면 차체 반폭 1.80–1.93 m | 완료 |

결론:
- 모델은 공기저항 없는 포물선이다. 초속 56.21 m/s이고, 포구 위치 보정과 경사 포탑 각도 변환은 [ballistics.py](ballistics.py)에 있다.
- 합격 기준은 히트박스 반폭의 1/3인 0.60 m다. 평지 0.22 m, 이동 0.30 m, 경사 0.31 m로 모두 통과했다.

### 1.2 조준 분해능 (사격 세션 후속 요청 1번)

- 코드는 [aim_resolution.py](aim_resolution.py)다. 데이터는 `data/aimres_20261230_122134.csv`(한 틱 응답)와 `data/aimloop_20261230_122134.csv`(닫힌 루프 조준)에 있다. 원본 /info는 `data/aiminfo_20261230_122134.csv`다.
- 한 틱(0.534 s) 회전량은 weight × 속도 × 0.534 s다. weight 0.005–1.0 전 구간에서 최소 단계가 없다.
  - 방위는 40°/s로 돈다. weight 0.005에서는 한 틱에 0.107°다.
  - 고각은 올릴 때와 내릴 때 모두 5.0°/s다. weight 0.005에서는 한 틱에 0.013°다.
- 예전에 본 "최소 2.1°"는 실험 제어기의 weight 하한 0.1 때문이었다.
- weight 하한을 0.01 이하로 두면 최종 오차가 방위 0.05°, 고각 0.02° 안으로 들어온다. 걸리는 시간은 3–7틱(1.6–3.7 s)이다.
- 130 m에서 옆 0.11 m에 해당하므로, 명중 기준 0.6 m보다 훨씬 작다.
- 결론은 사격 세션에 전달했다(2026-12-30).

### 1.3 적 기동 예측 (사격 세션 후속 요청 2번, 2027-01-01)

결과 문서는 [motion_prediction.md](motion_prediction.md), 표 원본은 `data/predict_report.md`다.

- 적은 Simulation 모드에서 움직이지 않아서, 같은 전차 모델인 아군 전차를 15분 무작위로 몰아 그 /info를 적의 참값으로 썼다. 1.7분짜리 예전 기록(`drive_20261230_124513.csv`)도 함께 쓴다.
- 적 위치는 /info `enemyPos`로 0.5 s마다 전체 정밀도로 온다. `enemySpeed`·`enemyBodyX`도 온다(아군 필드로 뜻을 확인, 적 필드는 직접 확인 못 함).
- /info 속도·차체 방위·선회율·가감속으로 만든 등가속 선회 모델(hswa)이 가장 좋다. 움직이는 표적에서 평균 오차는 1 s에 0.83 m, 2 s에 3.4 m다. 정면 반폭 1.8 m 안 비율은 각각 89%, 62%다.
- 남는 오차는 조종 입력이 바뀌어서 생긴다. 칼만 필터나 학습은 지금 근거가 없다. 명중률은 예측 시간(근거리)이 더 크게 좌우한다.
- 코드: `drive_maneuvers.py`(주행 기록 서버), `predict_motion.py`(hs·hsw·hswa 모델, 움직이는 표적 표 추가).

### 1.4 리드 계산 구현과 검증 (사격 세션 후속 요청 3번, 2027-01-01)

결과 문서는 [lead_results.md](lead_results.md), 표 원본은 `data/lead_report.md`, `data/leadfire_report.md`다.

- `lead.py`: `solve_lead`(고정점 반복, 안 되면 이분법), `plan_shot`(가장 이른 발사 틱), `predicted_miss`(사격 판단), `hswa_from_info`(적 예측).
- 선회시간을 반복에 안 넣으면 216개 조건 전부 수렴한다(반복 최대 9, |T'| 최대 0.41). 넣으면 |T'|가 11.7까지 커진다. 그래서 틱마다 '다음 틱에 쏠 해'를 따라가는 방식을 권한다.
- 오프라인 교전(기록 주행, hswa 예측)의 명중 비율은 30 m 95%, 60 m 89%, 90 m 74%, 120 m 49%다. 참값 예측으로 쏜 발은 모두 맞는다.
- 평지 최소 교전 거리는 약 18 m(고각 하한 -5°)다. 19.5 m/s로 근거리를 가로지르는 적은 포탑 선회 한계 때문에 지나간 뒤에야 쏜다.
- 가상 이동 표적 실사격 24발은 모두 가상 명중이다(최근접 평균 0.13 m).
- `/get_action` 요청의 `turret`(x, y)가 그 틱의 포탑 각도다(오차 0.005° 안). 사격 판단에 이 값을 쓴다.

### 1.5 문서 수정 (미커밋)

- `docs/srs.md`: TBD-16(사정거리), TBD-18(탄도)을 이번 결과로 바꿨다. 용어 "조준 완료 예상 시간"의 포각 속도는 5°/s로 고쳤다.
- `docs/sdd.md`: 도달 가능 A, 조준 가능성 P, 근거리 유불리 판정, 선조준의 탄도 상수와 포각 속도(5°/s)를 바꿨다.
- `experiments/SIM_ACCESS.md`: 5절 "2026-12-30에 더 확인한 것"과 6절 "2027-01-01에 더 확인한 것"(`/get_action`의 turret 값 등)을 추가했다.
- `run_experiment.py`: 포각 속도 상수를 5°/s로 고쳤다.

## 2. 사격 세션 요청 2·3번 내용

사격 세션이 넘긴 후속 요청 중 2번과 3번이 다루는 내용이다. 2번(1.3절)과 3번(1.4절)은 2027-01-01에 마쳤다. 아래는 원래 요청 내용이다.

### 2번. 적 기동 예측

- **목적:** 탄도는 계산으로 해결됐으니, 남은 명중 오차가 적의 움직임을 얼마나 잘 예측하느냐에서 얼마나 나오는지 본다.
- **알아낼 것:**
  - 적 위치를 어떤 주기와 정밀도로 받는지 (/info 약 0.5 s, 소수 자릿수)
  - 적이 직진·선회·가감속할 때 예측 시간(1–2.3 s)별 위치 오차
  - 예측 방식별 비교 (두 점 차분, 여러 점 회귀)
- **확인할 제약:** 적은 Simulation 모드에서 움직이지 않는다. Versus 모드에서는 적을 몰 수 있지만 /info 위치가 멈춘다.
- **완료 기준:** 예측 시간별 위치 오차 표. 학습이나 칼만 필터 같은 더 복잡한 예측이 필요한지 판단할 근거.
- **결과:** 1.3절과 [motion_prediction.md](motion_prediction.md). 예전 미완성 파일은 마무리해서 결과에 썼다.

### 3번. 리드 계산 구현과 검증

- **목적:** 움직이는 적을 쏠 때 포탑이 도는 시간과 포탄이 날아가는 시간 동안 적이 움직이는 것을 반영한 조준점을 계산한다.
- **할 일:**
  - `ballistics.aim_at()` 위에 반복 계산을 구현한다.
  - 적 속도, 거리, 방향(접근·이탈·횡단)을 바꿔 가며 계산이 수렴하는지, 몇 번 만에 수렴하는지 오프라인으로 확인한다.
  - 1번(조준 분해능)과 2번(예측 오차) 결과를 반영한다. 적 위치 예측은 `predict_motion.predict('hswa', ...)`를 쓴다.
  - 가능하면 시뮬레이터에서 실사격 몇 발로 확인한다.
- **특히 볼 조건:** 고각 선회가 반복에 들어가는 경우와 근거리 횡단(방위 선회 속도 40°/s에 가까운 경우).
- **참고:** 고각 속도는 6 / 3.5°/s가 아니라 5°/s다(1.2절). 검토 문서 5.3절의 수렴 조건 근사도 이 값으로 다시 봐야 한다.
- **완료 기준:** 조건별 수렴 여부 표. 실사격을 했다면 명중률.
- **결과:** 1.4절과 [lead_results.md](lead_results.md).

## 3. 남은 일

| 항목 | 내용 | 비고 |
|---|---|---|
| 4. lag 재측정 | 이동 사격 10발 정도로 lag를 다시 맞춰 0.038 s(E3), 0.032 s(E3b)와 비교 | 사격 세션 요청 4번. 이 세션에서 할 수 있음 |
| 사격 판단 구현 | 차체 자세(/info)가 연속 3번 같을 때만 발사 + `lead.predicted_miss` ≤ 0.5 m | 실험이 아니라 사격 판단 구현 일 |
| 검토 문서 포각 속도 | `docs/studio541_modeling_review.md` 59행 등의 6 / 3.5°/s를 5°/s로 | 사격 세션 문서. 그쪽에 알림 |
| 사격 세션에 2·3번 결과 알림 | motion_prediction.md, lead_results.md | 아직 안 알림. `/get_action`의 turret 값을 쓰라는 것과 최소 교전 거리 18 m도 전달 |
| 문서 개정 이력 | `docs/srs.md`·`docs/sdd.md` 개정 이력 표에 행 추가 | 작성자 이름 필요 |
| 커밋 | 위 파일 모두 미커밋 | 커밋 범위는 사용자가 정함. `experiments/planning/m4/*`, `threat_assesment/`는 다른 작업 |
| 시뮬레이터 설정 복원 | 지금은 Simulation 모드, Simple Flat, 요청 간격 0.1 | 사용자가 그대로 두라고 함. 복원 명령은 아래 |

```powershell
powershell -ExecutionPolicy Bypass -File D:\work\armorithm\experiments\ballistics\sim_prefs.ps1 -Restore
```

## 4. 파일 목록

| 파일 | 내용 |
|---|---|
| [results.md](results.md) | 탄도·히트박스 실험 결과 |
| [ballistics.py](ballistics.py) | 탄도 모델 (`trajectory`, `aim_at`, `barrel_direction`, `reported_elevation`) |
| [run_experiment.py](run_experiment.py) | 사격 실험 서버 |
| [fit_constants.py](fit_constants.py) | 상수 피팅 |
| [check_slope.py](check_slope.py) | 경사 가설 비교 |
| [hitbox.py](hitbox.py) | 히트박스 분석 |
| [aim_resolution.py](aim_resolution.py) | 조준 분해능 실험 서버 |
| [motion_prediction.md](motion_prediction.md) | 적 기동 예측 결과 |
| [drive_maneuvers.py](drive_maneuvers.py) | 무작위 주행 기록 서버 |
| [predict_motion.py](predict_motion.py) | 기동 예측 모델과 오차 분석 |
| [lead_results.md](lead_results.md) | 리드 계산 검증 결과 |
| [lead.py](lead.py) | 리드 계산 (`solve_lead`, `plan_shot`, `predicted_miss`, `hswa_from_info`) |
| [lead_check.py](lead_check.py) | 리드 오프라인 검증 (수렴 스윕, 교전 시뮬레이션, 근거리 횡단) |
| [lead_fire.py](lead_fire.py) | 가상 이동 표적 실사격 서버와 분석 |
| [sim_prefs.ps1](sim_prefs.ps1) | 시뮬레이터 설정 바꾸기·복원 |
| `data/shots.csv` | 전체 사격 기록 277발 |
| `data/drive_*.csv`, `data/drive_act_*.csv` | 주행 기록 (/info, /get_action) |
| `data/leadfire_*.csv` | 리드 실사격 기록 (발, /info, 틱) |
| `data/*_report.md`, `data/fit_result.json` | 분석 결과 |
