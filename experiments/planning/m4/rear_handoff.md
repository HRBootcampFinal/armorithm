# 후진 주행(SRS-1-MAN-002) 구현 전 측정 요약 (구현 세션 전달용, 2026-12-23)

브랜치 `integrate/rear-exposure-astar-rys` (커밋 06b8a18). 측정만 했고 운용 코드(`tank_autonomy/`)는 고치지 않았다.
자세한 표와 근거:
- [rear_exposure_results.md](rear_exposure_results.md): 1차, 12-22 실측 24판
- [rear_face_weight_results.md](rear_face_weight_results.md): 2차, 맞은 면 판정, REAR_W 시험

## 결론

1. **맞은 면은 탄착점 위치로 정해진다.** 맞은 시각 차체 중심에서 본 탄착 좌표 방향이 피해 로그와 13발 중 11발 맞았다. 적 방향으로 판정하면 맞은 시각 기준 7/13, 쏜 시각 기준 4/13이다. 적이 정면 15~20°에 있어도 탄착점이 차체 중심 4~6.5 m 뒤면 후면 피해(20)가 났다(B1 기준선 첫 발, 5판 중 4판).
2. **A1·A3 회피에는 후면 노출이 있다.** 판당 평균은 지난 지표(그 시각 적이 후면 ±41°)로 3.3초(A1)와 3.6초(A3), 포탄 도착 시각 기준으로 2.2초와 2.8초다. 노출은 발견 3~4초 뒤 4번 진지로 약 65° 꺾은 직후 시작한다. 회피 판에서 진짜 피격은 지금까지 0이다(12-22 12판, 12-23 6판).
3. **REAR_W만 올려서는 풀리지 않는다.**
   - 0.5~2에서는 경로가 바뀌지 않는다.
   - 4에서 A3은 진지 1로 가서 후면 노출이 0이 된다. 대신 노출이 약 2초, 도착이 약 7초 늘었다.
   - A1은 실제 시뮬레이터에서 도중에 다시 판단하는 일이 반복돼 판마다 결과가 달랐다: 진지에서 보여 실패 1판, 성공 1판, 후면 5.2초로 성공 1판.

## 구현에 주는 뜻

- **후면 노출 지표를 먼저 바꿀 것.** 지금 `rear_exposed_s`(적 방향 기준)는 피해와 직접 연결되지 않는다. 후진 효과를 재려면 피해 기준 지표가 필요하다. 예: 피격 시 피해 기댓값, 또는 탄착점 기준 면. 운용 코드는 탄착점을 미리 알 수 없으므로 어떤 근사를 쓸지가 설계 문제다.
- **후진을 넣을 자리는 A1·A3의 "꺾은 직후" 구간이다.** 그 시점의 상태:
  - 속도는 이미 8.6~10.7 m/s다. 멈추는 시간이 든다.
  - 적은 정후방 19~30° 안, 76~88 m 거리에 있다.
  - 구간 길이는 2.8~3.9초, 31~38 m다.
  - 후진 최고 속도는 8.35 m/s로, 전진 19.4 m/s의 절반이 안 된다.
- **B1·B4 회피의 후면 노출은 짧다.** 0~2.3초이고 경계 근처(정후방과 35~40°)라 후진 효과가 작다.
- **기준선(회피 안 함)에서 진짜 피격은 B1·B4에만 있다.** B1은 판마다 후면 1~2발을 맞았다.

## 측정에서 바로잡을 것

- **결과 json의 `hit_us`는 피격 여부로 쓰면 안 된다.** 탄착점이 우리 근처 약 5 m 안이면 벽이나 지형에 맞아도 참이 된다. 12-22 24판에서 `hit_us`인 11발 중 진짜 피격은 5발이다. A3 기준선 "맞음 3판"은 모두 벽이나 지형이었다. 진짜 피격은 시뮬레이터 로그의 `damage:` 줄(5/10/20)과 `Bullet Blue:` 좌표로 확인한다.
- **포탄 결과 수신 시각 - 쏜 시각이 거리/56.5 m/s보다 중앙값 약 0.4초 길었다.** 수신 지연이 섞였을 수 있다.

## 이미 있는 코드

- `tank_autonomy/act/maneuver/rear_exposure.py`: `is_rear_exposed`, `rear_exposed_track_mask`, `should_reverse`(히스테리시스), `edge_traversal_time_s`(후진 간선은 후진 속도로 잼)
- `tank_autonomy/decide/planning/m4/evade.py`: 후보마다 `rear_exposed_s`를 계산하고 `cost_s += REAR_W * rear_exposed_s`를 더한다. `REAR_W = 0`이다.
- 실험 코드(`experiments/planning/m4/`, git 미추적):

| 파일 | 하는 일 |
| --- | --- |
| `rear_exposure_report.py` | 실측 기록에서 후면 노출과 피해 로그 읽기 (공용 함수) |
| `rear_segments.py` | 후면 노출 구간과 시작 상황(달리던 중, 꺾은 직후, 출발 직후) |
| `hit_face.py` | 맞은 면 세 방법(쏜 시각, 맞은 시각, 탄착점)과 피해 로그 비교 |
| `rear_impact.py` | 포탄 도착 시각 기준 후면 노출 |
| `rear_weight.py` | REAR_W를 바꿔 시뮬레이터 없이 여러 판 (`run`, `report`) |
| `sim_rear_w.py` | 실제 시뮬레이터용 우리 서버, `M4_REAR_W`로 REAR_W만 바꿈 |
| `reverse_compare.py` | 발견 순간에서 전진과 후진 비교 (시뮬레이터 없이, 후진 추종은 실측 안 함) |

## 기록 (git 제외, `D:\work\armorithm\logs\`)

| 기록 | 위치 |
| --- | --- |
| REAR_W 0 실측 24판 (A1·A3·B1·B4 × 회피, 기준선 × 3판) | `logs/M4/m4_5_*_1222_17xxxx`, `logs/M4/m4_5_*_1222_18xxxx` (`.json`, `_track.csv`) |
| 12-19 실측 (맞은 면 비교에 B1·B4 기준선 8발 사용) | `logs/M4/m4_5_*_1219_*` |
| REAR_W 4 실측 6판 | `logs/M4_rearw/sim_w4/` |
| REAR_W 0~4 빠른 측정 150판 | `logs/M4_rearw/runs.jsonl` |
| 시뮬레이터 로그 사본 (피해량·탄착 좌표) | `logs/M4_sim/player_1219_*.log`, `player_1222_rear_runs.log`, `player_1223_rearw4.log` |

## 다시 만들기

```powershell
uv run python -m experiments.planning.m4.rear_segments logs\M4 --since 1222_1730 --detail
```

```powershell
uv run python -m experiments.planning.m4.hit_face logs\M4
```

```powershell
uv run python -m experiments.planning.m4.rear_impact logs\M4 --since 1222_1730
```

## 시뮬레이터 실측 요령 (Tank Challenge v2.3.10.1)

1. Mode는 Versus다. Simulation 모드에서는 적 서버로 주행 요청이 가지 않는다.
2. 주행 요청은 Blue Url(6000)·Red Url(6100)로 가고, `/init`·`/update_obstacle`·`/info`는 Request Port(5000)로, 포탄 결과는 Enemy Request Port(5100)로 간다. 우리 서버는 6001, 적 서버는 6100에 띄우고 다음 세 개로 넘긴다:
   - 6000→6001: 빈 장애물 목록을 버리고 `/init` 1.5초 뒤 목록을 다시 보내는 전달 프로그램
   - 5000→6000, 5100→6100: 단순 HTTP 전달
3. 판마다 적 서버와 우리 서버를 새로 띄운다. 그다음 Run 메뉴에서 **Tracking Mode를 끄고** Restart를 누른다. 켠 채로 Restart하면 시뮬레이터 안에서 NullReferenceException이 난다. Start만 누르면 `/init`이 오지 않는다.
4. 메뉴는 두 번 눌러야 열린다. 시뮬레이터는 실제 마우스 입력만 받는다.
5. "맵이 다름"이 나오면 File → Load Map → `data/maps/m4_near_map.map`을 다시 불러온다.
6. 판이 끝나면 `Player.log`(`%USERPROFILE%\AppData\LocalLow\BANGBAEDONG VALLEY Co.,Ltd\tank challenge\`)를 `logs/M4_sim/`에 복사한다. 시뮬레이터를 두 번 다시 켜면 사라진다.

## 열린 질문

- 피해 기준 후면 지표를 운용 코드에서 어떻게 근사할지. 탄착점은 미리 알 수 없다.
- 회피 판에서 진짜 피격이 0이므로, A1·A3 후면 노출 3초가 실제 피해로 이어지는지는 아직 모른다.
- A1이 실제 시뮬레이터에서 도중에 다시 판단하는 이유. 빠른 측정에서는 0번이다. 기록: `logs/M4_rearw/sim_w4/m4_5_A1_evade_1223_*`
