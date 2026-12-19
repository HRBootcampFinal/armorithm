# tank_v5: 파티클 필터에 인식 오차 연결

> **실행 위치 (armorithm 저장소)**: 저장소 맨 위 폴더에서 `python -m` 으로 실행합니다. 아래 본문의 `python 파일.py` 는 예전 단독 폴더 기준 표기입니다.
> ```
> python -m tank_autonomy.sense.tracking.enemy_predictor.noise_compare --synthetic
> python -m tank_autonomy.sense.tracking.enemy_predictor.noise_test --synthetic
> python -m tank_autonomy.sense.tracking.enemy_predictor.test_tracker logs/run_...
> ```
> 다른 코드에서 쓸 때: `from tank_autonomy.sense.tracking.enemy_predictor.enemy_track import EnemyTracker`


handoff_C1.04 버전(속력 입력 포함)에 **인식팀 정확도 입력**을 연결한 버전. 인식 오차를 안 주면 결과가 이전 버전과 **완전히 같음** (정답 입력·속력 유무 모두 확인).

## 바뀐 파일
| 파일 | 변경 |
|---|---|
| `particle_predictor.py` | `update()` 에 `sigma_pos`, `sigma_heading`, `heading_flip`, `confidence` 추가. (ESS 는 위험판단 팀과 합의 전이라 제외) |
| `enemy_track.py` | `observe()` 에 `confidence`, `heading_flip` 추가. `sigma_pos`·`heading_sigma` 를 파티클 필터에도 전달. confidence 0.2 미만 관측은 버림. E18 형식은 그대로 |
| `noise_test.py` (새 파일) | 정답 경로에 인위적 인식 오차를 넣어 파티클 '기존' vs '오차 반영' 비교 |
| `noise_compare.py` (새 파일) | 같은 시험을 정지 가정·칼만·파티클 세 모델로 비교 (결과: `results/noise_compare_synthetic.csv`) |
| `변경_인식오차.diff` | handoff_C1.04 대비 변경 내용 |

전달용 묶음은 `handoff_C1.04_v0.3.zip` (이 폴더의 두 파일과 같음).

## 세 모델 비교 실행
```
python noise_compare.py logs/run_YYYYmmdd_HHMMSS                      # 오차 조건 5가지 전부
python noise_compare.py logs/run_... --pos 5 --head 15 --flip 0.1      # 인식팀 실제 오차값 하나로
python noise_compare.py --synthetic                                   # 가상 데이터
```
`common_eval.py` 는 관측에 오차를 넣지 않으므로, 파티클 파일만 바꿔 돌리면 결과가 이전과 똑같이 나옴.

나머지(`kalman_predictor.py` = tank_v4, `common_eval.py`·`eval_particle.py`·`synth_enemy.py`·`test_tracker.py` = tank_v3)는 시험용으로 함께 둠.

## 사용
```python
trk.observe(
    t,
    x,
    z,
    heading,
    sigma_pos=4.0,  # 인식 위치 오차 표준편차 (m)
    heading_sigma=15.0,  # 차체 방향 오차 표준편차 (도)
    heading_flip=0.05,  # 방향이 180° 뒤집혀 올 확률
    confidence=0.8,
)  # 인식 신뢰 점수 0~1 (없으면 생략)
```
안 주는 값은 '오차 없음'으로 처리. 인식팀 정확도 시험 결과(위치 오차, 방향 오차, 뒤집힌 비율)가 나오면 그 값을 넣으면 됨.

## 어떻게 반영하나 (파티클 필터)
1. **가능도 폭**: 위치 √(12² + sigma_pos²) m, 방향 √(40² + sigma_heading²)° → 부정확한 관측에 덜 휘둘림
2. **위치 흩뿌리기**: 리샘플링 뒤 위치를 관측값에 고정하지 않고 N(관측값, sigma_pos²) 로 흩뿌림 → 인식 오차가 예측 반경에 들어감
3. **방향 뒤집힘**: 가능도를 '맞는 방향 (1−flip) / 반대 방향 flip' 혼합으로 계산
4. **confidence**: 로그 가능도에 곱해 약하게 반영. 0.2 미만은 `enemy_track` 에서 버리고 이유 기록
5. **heading=None**: 위치만으로 갱신 (첫 관측이면 방향 무작위). 이전에는 0°로 채웠음

칼만 필터를 쓸 때는 sigma_pos·heading_sigma 를 관측 잡음 R 로 쓰고, confidence 가 낮으면 R 을 1/confidence 배로 키움.

## 시험 결과 (가상 주행 30분, 평가 20분, `python noise_test.py --synthetic`)
> 참고: 아래 표는 예전 이동 범위 `AREA = (0, 100, 0, 150)` 기준입니다. 저장소의 `area.py`('ㄴ'자 구역 바깥 직사각형 (0, 130, 0, 140)) 기준 결과는 `results/noise_compare_synthetic.csv` 에 있습니다.

반경 보정 없이 모델 반경 그대로. 형식: 평균 오차(m) / 95% 적중률 / 평균 95% 반경(m)

| 인식 오차 조건 | 모델 | 1초 뒤 | 5초 뒤 | 10초 뒤 |
|---|---|---|---|---|
| 없음 | (같음) | 4.5 / 0.98 / 9.4 | 28.0 / 0.91 / 45.7 | 43.6 / 0.83 / 65.2 |
| 위치 2m·방향 5° | 기존 | 5.2 / 0.89 / 9.1 | 28.5 / 0.90 / 44.4 | 43.9 / 0.81 / 64.6 |
| | 오차 반영 | 5.2 / **0.96** / 10.6 | 28.4 / 0.91 / 45.3 | 43.7 / 0.83 / 65.0 |
| 위치 5m·방향 15° | 기존 | 7.8 / 0.67 / 9.5 | 29.4 / 0.89 / 45.7 | 44.0 / 0.82 / 65.4 |
| | 오차 반영 | 7.6 / **0.96** / 15.5 | 29.3 / 0.91 / 46.7 | 43.9 / 0.82 / 65.4 |
| 위치 10m·방향 30° | 기존 | 13.0 / 0.32 / 9.3 | 31.2 / 0.82 / 44.9 | 44.4 / 0.82 / 65.2 |
| | 오차 반영 | 12.7 / **0.95** / 25.6 | 31.1 / 0.90 / 50.8 | 44.3 / 0.84 / 66.7 |
| 위치 5m·방향 15°·뒤집힘 10% | 기존 | 8.5 / 0.65 / 9.6 | 29.9 / 0.87 / 45.5 | 44.0 / 0.83 / 64.7 |
| | 오차 반영 | 8.7 / **0.95** / 17.5 | 31.1 / 0.92 / 51.3 | 44.4 / 0.84 / 67.2 |

- **핵심**: 기존 모델은 인식 오차가 커질수록 1초 뒤 95% 반경이 9 m 그대로라 적중률이 0.32까지 떨어짐 (반경을 믿을 수 없음). 오차 반영 모델은 반경이 오차만큼 넓어져 0.95~0.96 유지
- 평균 오차는 거의 같음. 인식 오차 자체를 줄여 주는 기능은 아니고, **불확실성을 정직하게 알려 주는** 기능
- 10초 뒤 적중률 0.82~0.84는 오차 없음일 때도 같은 수준 (원래부터 있는 경향). `calibrate.py` 가 만드는 반경 보정(calibration.json)으로 맞춤 (아래 "예측 반경 보정")
- 가상 데이터 결과임. 실제 수집 로그로는 `python noise_test.py logs/run_...` 로 다시 확인 필요
- `test_tracker.py` 형식 검사(null 규칙, predicted 표시) 위반 0

## 남은 일
- 인식팀 정확도 결과가 나오면 sigma_pos·heading_sigma·heading_flip 값 확정 (거리별로 다르면 관측마다 넘기면 됨)
- 인식팀 출력 형식이 공분산 [xx, xz, zz] 이면 sigma_pos = √(최대 고유값) 으로 바꿔 넘기기 (지금은 등방 오차만 받음)

## 예측 반경 보정 (calibration.json)
E18 의 `radius95` 가 dt(1~10초)마다 실제로 95% 를 덮도록 배율을 곱함. `enemy_track.py` 옆에 `calibration.json` 이 있으면 자동 적용, 없으면 보정 없이 동작.
```
python -m tank_autonomy.sense.tracking.enemy_predictor.calibrate --synthetic /tmp/synth_calib   # 가상 주행 (지금 올라간 파일)
python -m tank_autonomy.sense.tracking.enemy_predictor.calibrate logs/run_...                   # 수집 로그로 다시 만들기
```
가상 주행 60분 기준, 확인용 구간(뒤 2/3) 95% 적중률 (보정 전 → 후):

| dt | 파티클 | 칼만 |
|---|---|---|
| 1초 | 0.99 → 0.97 | 0.86 → 0.94 |
| 5초 | 0.96 → 0.96 | 0.91 → 0.95 |
| 10초 | 0.87 → **0.95** (반경 74 → 89 m) | 0.95 → 0.95 |

지금 파일은 가상 주행으로 만든 값. 실제 수집 로그가 쌓이면 그 로그로 다시 만들어야 함.

## 시뮬레이터 Restart 연결 (C1.01 → C1.03)
`EnemyTracker` 는 시뮬레이터와 직접 연결되지 않으므로, `/init` 을 받는 시뮬레이터 연동(C1.01)이 알려 줘야 판이 바뀐 걸 정확히 앎.
둘 중 하나를 쓰면 됨 (C1.01 담당과 협의).

```python
# 방법 1. /init 을 받을 때 직접 호출
tracker = EnemyTracker()
def on_init():                      # C1.01 의 /init 처리 함수 안에서
    tracker.on_sim_restart()        # 판 번호를 정해 두었으면 on_sim_restart(episode_id="ep-0003")

# 방법 2. 관측 메시지에 판 번호를 붙여 넘김 (C1.01 이 /init 마다 번호를 바꿔 프레임에 붙임)
tracker.observe(t, x, z, heading, episode_id=frame.episode_id)
```
- 둘 중 하나라도 쓰기 시작하면, 시각이 되돌아간 관측은 Restart 로 추측하지 않고 **늦게 온 관측으로 버림** (인식 처리가 밀려 순서가 바뀐 관측 때문에 트랙이 지워지지 않음)
- 방법 2 는 이미 끝난 판 번호의 관측(Restart 직전에 찍혀 늦게 도착한 관측)도 걸러 냄
- 아무것도 연결하지 않으면 예전처럼 시각으로 추측 (`RESTART_BACK` 1초, `RESTART_T0` 2초)
