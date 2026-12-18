# 임의로 가정한 입력 형식 (실제 데이터를 받으면 여기부터 바꾼다)

작성 2026-12-15. 인식팀 Feature는 **제공 가능 여부만 확인**됐고 실제 형식은 정해지지 않았다.
아래 형식은 Claude Code가 임의로 정한 것이다. 엔진(위험 판단)은 `inputs/model.py`의 자료형만 보므로,
실제 형식을 받으면 **해당 어댑터 함수 하나와 이 문서만** 고치면 된다. 기계용 목록은 `assumptions.py`에 있다
(ID가 서로 맞는지 `tests/test_risk_inputs.py`가 검사).

## 바꾸는 순서

1. 받은 형식 예시를 `tests/fixtures/`에 저장한다.
2. 표의 "바꿀 곳" 함수를 고친다. 반환 자료형(`EnemyTrack`, `TerrainGrid`, `TurretSpec`)은 그대로 둔다.
3. 이 문서와 `assumptions.py`에서 해당 항목을 "확정"으로 바꾼다 (항목은 지우지 않는다).
4. `python -m unittest discover -s tests`를 실행한다.

## 가정 목록

| ID | Feature | 가정 내용 | 바꿀 곳 | 확인 상대 |
|---|---|---|---|---|
| A-01 | E01·E04·E07·E11·E14·O02 | 트랙 메시지 `perception.tracks/0-assumed`: `t_gen` + `tracks[]`, 필드 이름·단위·방위 기준 (아래 예시) | `inputs/perception_adapter.py: parse_tracks` | 인식·추적팀 |
| A-02 | E01 | 위치 공분산 `pos_cov` = [σxx, σxz, σzz], 단위 m² | `perception_adapter._cov` | 인식·추적팀 |
| A-03 | E04 | 속도 = `speed`(m/s) + `heading_deg` (방위 0°=+z, 시계 방향) | `perception_adapter._velocity` | 인식·추적팀 |
| A-04 | E07 | 포구 방위 `muzzle_az_deg`(월드 방위) + `muzzle_sigma_deg`(1σ, 도) | `perception_adapter.parse_tracks` | 인식·추적팀 |
| A-05 | E14 | 트랙 상태 3종 OBSERVED / PREDICTED / LOST, 시각은 sim_time(s) | `perception_adapter.TRACK_STATES` | 인식·추적팀 |
| A-06 | E11 | `cls` 문자열 + `confidence` 0~1 | `perception_adapter.parse_tracks` | 인식·추적팀 |
| A-07 | O02 | 적 차체 방위 `body_az_deg`(월드 방위), 없으면 null | `perception_adapter.parse_tracks` | 인식·추적팀 |
| A-08 | V01 | 격자 `terrain.grid/0-assumed`: 원점, 셀 크기, nx·nz, `height_m`(행=z), `blocked` | `inputs/terrain_adapter.py: parse_grid` | 인식·추적팀 |
| A-09 | V01 | 격자를 받기 전 대안: 추출 높이맵(Terrain06) + `/update_obstacle` 상자 | `terrain_adapter.grid_from_local` | — (로컬 대안) |
| A-10 | O07 | 포탑 사양 `turret.spec/0-assumed`: 선회 °/s per weight, 고저 °/s, 고저각 하한·상한 | `inputs/turret_adapter.py: parse_spec` | 인식·추적팀 / 기동·사격팀 |
| A-11 | O07 | 받기 전 로컬 값 **[시뮬레이터 실측 2026-12-15, v6]**: 선회 40×weight °/s, 고저 5.0×weight °/s (이전 5.3), 고저각 **차체 기준** −5~+10°. `playerTurretY`는 월드 고각이라 기울어진 곳에서는 범위를 벗어나 보임 (v5 9.44~9.75°도 이 효과) | `config/risk_engine.json: turret_local` | — (verification/v6_measure) |
| A-12 | V07·V08·T03 | 아군 상태의 출처는 **입력 모드별 가용표**로 정한다 (`config input.mode`). simulation: `/info` player* (`playerTurretX` = 포탑 월드 방위, `playerTurretY` = 포신 월드 고각). 체력은 두 모드 모두 쓰지 않음(`Q_NOT_AVAILABLE`). 갱신이 멈춘 값은 `Q_FROZEN`으로 값을 내보내지 않음 (F1~F7, `docs/입력품질_코드_정의.md`) | `inputs/availability.py`, `inputs/freeze.py` | C1.01 시뮬레이터 연동 |
| A-13 | O14 | `/update_bullet {x, y, z, hit}`. `hit`은 'terrain' 또는 장애물 이름(예: House002_9) 관측. 적 탄이 우리 전차에 맞으면 **적 서버**로 `hit = "blue"` (팀 B안 문서, 우리 로그로는 미관측) → 평가 피격 판정에만 쓰고 엔진은 읽지 않음. 맵 밖 탄착은 보고 없음, 맵 안에서도 일부 누락 (v6) | `sim_adapter.parse_bullet`, `evaluation/ground_truth.py: gt_versus` | C1.01 시뮬레이터 연동 |
| A-14 | 전체 | 인식 메시지에 에피소드 번호가 없다. 이전 에피소드 메시지는 sim_time으로만 가린다 | `inputs/receiver.py: _on_tracks` | 인식·추적팀 |
| A-15 | V07·V08 | **versus 모드**: `/info`의 아군 위치·차체·체력은 멈추거나 고정이라 읽지 않는다. 아군 위치·포탑은 `/get_action` 요청 본문 `position`·`turret`(0.01 반올림)에서 읽고, 속도는 위치 변화로 계산. 차체 방향은 제공 안 됨. 근거: 팀 B안 검증 문서 3-4 (2026-12-10). **우리 versus 로그로는 미검증** (정지 중 0.01 떨림이 versus에서도 있는지 미확인) | `inputs/availability.py`, `sim_adapter.parse_action` | C1.01 시뮬레이터 연동 (versus 실측 로그) |
| A-16 | T03 | `/init` 설정(우리 서버 응답)의 `blStartX`·`blStartZ`를 아군 시작 위치로 쓴다 (재시작 뒤 첫 값이 이전 에피소드 값인지 확인, F6). `rdStart*`(적 시작 위치)는 읽지 않는다 | `inputs/receiver.py: _on_init`, `replay/sanitize.py` | — |
| A-17 | V01·L3 | `/update_obstacle` 장애물 상자는 높이 정보가 없어 **가시선을 완전히 막는 것으로 본다**. 상자는 실제 집 충돌 범위보다 −x 쪽으로 2~3 치우쳐 있어(팀 B안 문서) 옮긴다. D-2(v0.5.0): 받은 상자를 맵 파일과 대조해 맵을 식별하고 `zones.obstacle_offset_by_map` 값을 쓴다(shortdist 0 m, G-1 실측 근거 / longdist 2.5 m, 팀 문서). 식별 못 하면 `zones.obstacle_offset_x_m`(2.5 m, 3칸). source local 격자에만 적용 | `zones/los.py: viewshed`, `zones/threat.py: terrain_for_zones`, `zones/map_id.py` | 인식·추적팀(V01 격자에 장애물 높이 제공 여부) / C1.01 |
| A-18 | E07·L1·L2 | 트랙 `muzzle_az_deg`는 월드 방위(0 = +z, 시계 방향)이고 적의 실제 사격 방향이다. 적 차체 기울기는 트랙에 없어 고저각 한계를 적 주변 지형 최대 경사만큼 넓혀 판정한다 | `zones/threat.py: _enemy` | 인식·추적팀 |
| A-19 | L1·L2 | 적 탄도는 공기저항 없는 포물선(포구 속도 57.9 m/s, g 9.81, 포구 높이 지면 위 2.70 m, v5 모델)으로 본다. 탄도상 맞힐 수 없는 칸은 L1·L2가 아니라 L3다 | `zones/los.py: ballistic_angles` | —(v5 실측 모델, 오차 −4~+1%) |
| A-20 | 근거리 피신 | 도착 시간은 직선 거리와 v6 실측 가속·최고 속도로만 계산한다. 차체 회전 시간과 경사·경로는 넣지 않는다(낙관적). 직선 위 장애물이 있으면 '경로 확인 필요'로 표시만 한다 | `zones/escape.py: eta_s` | 기동팀(경로 계획) |

## 가정 형식 예시

```json
{
  "schema": "perception.tracks/0-assumed",
  "t_gen": 12.3,
  "tracks": [{
    "track_id": "T1", "state": "OBSERVED",
    "t_last_obs": 12.3, "t_first_det": 4.1,
    "position": {"x": 60.0, "z": 280.0}, "pos_cov": [1.0, 0.0, 1.0],
    "velocity": {"speed": 2.0, "heading_deg": 90.0},
    "muzzle_az_deg": 180.0, "muzzle_sigma_deg": 3.0,
    "body_az_deg": 180.0, "cls": "tank", "confidence": 0.92
  }]
}
```

빠진 값은 null로 둔다 (0으로 채우지 않는다). OBSERVED·PREDICTED인데 `position`이 없으면 Q_MISSING.

## 인식팀에 물어볼 것 (A-xx 확정용)

- 트랙 메시지가 /info와 같은 sim_time을 쓰는가, 에피소드(재시작) 번호를 넣어 줄 수 있는가 (A-05, A-14)
- 포구 방위 불확실성을 σ로 줄 수 있는가, 단위·기준(월드 / 차체 상대) (A-04)
- 소실(LOST) 뒤 예측(PREDICTED)을 인식팀이 하는가, 우리가 하는가 (A-05)
- 격자 셀 크기, 높이 기준(지면 / 해수면), 장애물 높이 포함 여부 (A-08)
