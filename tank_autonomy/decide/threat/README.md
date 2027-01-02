**V8.5** · [0.5m 위협구역 엔진과 실행 가이드](grid_v85/README.md) · [모델 포함 패키지](https://github.com/HRBootcampFinal/armorithm/releases/tag/v8.5)

# 위협 구역 판단 모델 (L1·L2·L3)

C1.04 위험 판단 중 **위협 구역 판단 모델**이다. 적 트랙(위치·포구 방위)과 지형·장애물을 받아, 맵 전체 칸마다 "아군이 이 칸에 있다면 적에게 얼마나 노출되는가"를 L1·L2·L3로 매긴 지도(`ThreatGrid`)를 만든다.

| 항목 | 값 |
|---|---|
| 버전 | **v0.7.7** (`config/threat/risk_engine_v0.7.7.json`, `param_version` "0.7.7". 원본 파일 sha256 `d1e98977…`, 저장소는 줄바꿈이 LF라 LF 기준 `c0da61ec…`). v0.7.6 설정 파일도 남겨 두었고, 그 파일로 읽으면 옛 동작이 된다 |
| 상태 | 인식팀 연동 전 기준 버전. v0.7.7의 장애물 격자·경계 처리 방식은 시험값 |
| 입력 | 아군 `/info`·`/get_action`, `/update_obstacle` 장애물 상자, 인식 트랙 묶음 |
| 출력 | `ThreatGrid`: 2 m 칸마다 등급, 하한·상한, 원인 트랙, 사유, 트랙별 레이어 |
| 실제 인식팀 연동 | **미연동**. 지금까지 결과는 모두 가짜(mock)·합성 트랙으로 만들었다 |

> **먼저 읽을 것**
> - 인식팀 입력 형식(`perception.tracks/0-assumed`)은 **임시 가정**이다. 목록: [ASSUMED_FORMATS.md](ASSUMED_FORMATS.md)
> - **NONE은 안전 보장이 아니다.** 알려진 트랙 기준으로 위협 근거를 찾지 못했다는 뜻이다. 탐지하지 못한 적은 지도에 나타나지 않는다.
> - 이 모델은 **지도만 만든다.** 탐지, 사격 결정, 회피 경로 선택은 하지 않는다.
> - 등급 자체의 실측 정확도는 **아직 측정하지 못했다** (실제 인식 결과가 없음).

## 등급 정의

| 등급 (코드) | 뜻 | 조건 |
|---|---|---|
| **L1** (3) | 지금 포구가 향한 좁은 부채꼴 | 보임 + 사거리 원 안 + 탄도상 맞힐 수 있음 + \|방위차\| ≤ α, α = `l1_k_sigma`(2) × σθ + `base_dispersion_deg`(0) |
| **L2** (2) | 1.5초 안에 포탑을 돌려 겨눌 수 있는 범위 (L1 제외) | 위 조건 + \|방위차\| ≤ 선회율 40 °/s × 1.5 s = 60° |
| **L3** (1) | 적에게 보이고 사거리 원 안 (L1·L2 제외) | 적 시점 가시선 + 190 m 안 + 사거리 원 안 |
| NONE (0) | 알려진 트랙 기준 위협 근거 없음 | 가려짐, 190 m 밖, 사거리 원 밖, 트랙 없음 |
| J_HOLD (4) | 입력 문제로 판단 보류 | 트랙 LOST·STALE·FROZEN, 포구 방위 없음, 지형 미수신, 경사 계산 실패. 장애물 경계에서 가시 여부를 확정할 수 없어 등급이 갈리는 칸 |
| J_NOT_CONFIGURED (5) | 설정값 null로 판정 불가 | 기본 v0.7.7 설정에서는 나오지 않음 |

- 보류 칸은 `lower`(적어도 이 등급)와 `upper`(최악 이 등급)를 함께 본다.
- 사거리 원 반지름 = 고저각 한계(−5°~+10°, 적 주변 지형 경사만큼 넓힘) 안에서 맞힐 수 있는 가장 먼 칸까지의 거리. 190 m는 가시선 계산 상한이지 실측 사거리가 아니다.
- 적 주변 경사(v0.7.6): 적 중심 반경 3.5 m 지형 칸에 평면을 맞춘 경사. 실패하면 0°로 두지 않고 J_HOLD.
- **원거리 모래시계**: 아군-적 거리 ≥ 150 m이고 아군이 적 포탑 원(반지름 1.34 m)의 두 접선 사이(정면·후면)에 있을 때만 포구 앞뒤 양방향으로 판정한다. 그 밖(150 m 미만, 측면, 아군 위치 모름)은 포구 한 방향.
- 얇은 장애물(v0.7.7): 칸 중심 사이에 놓여 칸이 0개가 되는 축만 한 칸으로 보완한다.
- 장애물 경계(v0.7.7): 적→칸 중심 선분을 장애물 상자와 연속 좌표로 대조한다. 상자 가장자리에서 0.71 m 안쪽이면 보임·안 보임 두 가정으로 계산하고, 등급이 갈리면 J_HOLD.
- 시나리오는 1:1이다. 트랙이 2개 이상 들어오면 엔진은 별개 적으로 보고 칸마다 최댓값으로 합친다. 같은 적을 서로 다른 ID로 보내지 않도록 인식팀과 합의가 필요하다.

## 사용법

```python
from tank_autonomy.decide.threat import config
from tank_autonomy.decide.threat.inputs import InputReceiver, Msg
from tank_autonomy.decide.threat.zones import compute_threat

cfg = config.load()                       # config/threat/risk_engine_v0.7.7.json
rx = InputReceiver(cfg)                   # 기본값 use_local_terrain=True: 로컬 높이맵 + 장애물 상자로 지형을 만듦

rx.process(Msg("init", init_body, t_recv))            # /init
rx.process(Msg("obstacles", obstacle_body, t_recv))   # /update_obstacle
rx.process(Msg("info", info_body, t_recv))            # /info (아군 필드만 읽음)
rx.process(Msg("tracks", tracks_body, t_recv))        # 인식 트랙 묶음 (perception.tracks/0-assumed)

frame = rx.frame(now_recv=t_now)          # InputFrame (품질 판정 포함)
grid = compute_threat(frame, cfg)         # ThreatGrid

grid.level_at(x, z)   # {"level", "lower", "upper", "cause", "occupied"} / 격자 밖이면 {"level": None, "reason": "격자 밖"}
grid.to_dict()        # 요약 (counts, reasons, flags). 칸 배열까지: to_dict(with_cells=True)
```

- 격자: 300 m 맵, 2 m 칸 → 150 × 150, `level[i = z, j = x]`. 단위 m, 방위 0° = +z 시계 방향, 시각 = sim_time(s).
- `process`는 예외를 밖으로 내지 않고 `ACCEPT`/거부 사유를 돌려준다.
- 지형이 준비되기 전에는 지도 전체가 J_HOLD다. 지형은 로컬 높이맵이 있으면 장애물 상자를 받은 뒤, 없으면 `Msg("terrain", …)`(인식팀 지형 격자, 가정 형식)를 받은 뒤 준비된다.
- 주요 `flags`: `alpha_deg`, `range_circle`, `muzzle_bidirectional`, `muzzle_one_direction`, `turn_time_to_own_s`, `tilt_slope`, `map_id`.

## 입력 품질 코드

엔진은 값을 쓸 수 없을 때 0이나 기본값을 채우지 않고 품질 코드를 남긴다 (`quality.py`).

| 코드 | 뜻 |
|---|---|
| `Q_OK` | 사용 가능 |
| `Q_MISSING` | 이 모드에서 와야 하는 필드가 없음 / null (일시 고장) |
| `Q_NOT_AVAILABLE` | 이 모드에서 구조적으로 쓸 수 없는 필드 (값이 있어도 읽지 않음) |
| `Q_FROZEN` | 값은 있으나 갱신이 멈춘 것으로 감지됨 (고장) |
| `Q_PREDICTED` / `Q_LOST` | 트랙이 예측값 / 소실 |
| `Q_STALE` | 판단 시각 대비 너무 오래됨 (트랙 1.5 s) |

## 구조

```
tank_autonomy/decide/threat/
  config.py             설정 읽기 (파일 오류 시 시작 안 함, 빠진 키를 기본값으로 채우지 않음)
  quality.py            품질 코드 Q_*
  assumptions.py        임의 가정 입력 형식 목록 (ASSUMED_FORMATS.md와 같은 내용)
  run_manifest.py       실행 때 적용한 설정 기록 (판단에는 안 씀)
  inputs/               입력 어댑터 + 세션·순서 규칙 + 품질 판정 → InputFrame
    receiver.py         InputReceiver, Msg
    model.py            입력 자료형 (적의 실제 값을 담을 필드가 없음)
    sim_adapter.py      /info 허용 목록 필드만 통과, /update_bullet, /update_obstacle
    perception_adapter.py  인식 트랙 (가정 형식)
    terrain_adapter.py  지형 격자 (가정 형식 + 로컬 높이맵 대안)
  zones/
    threat.py           compute_threat → ThreatGrid (L1·L2·L3)
    los.py              가시선, 탄도, 경사
    map_id.py           장애물 상자로 맵 식별 → 장애물 보정값
    boundary.py         장애물 상자와 시선의 연속 좌표 대조 (v0.7.7)
    escape.py           근거리 피신 안전지대 (참고용)
config/threat/risk_engine_v0.7.7.json   설정 (값마다 _basis에 근거·상태 기록)
tests/threat/                           시험
```

## 관찰자 원칙 (GT 차단)

- 운용 중에는 시뮬레이터가 주는 적의 실제 위치·각도를 쓰지 않는다 (팀 규칙 5장).
- `/info`는 아군 필드 허용 목록만 통과시키고, `enemy*`·`distance`는 읽지 않는다. player가 아닌 채널 메시지는 거부한다.
- 이 패키지는 평가·재생·mock 모듈을 import하지 않는다. `tests/threat/test_threat_v076.py`가 검사한다.

## 데이터 파일 (저장소에 없음)

공개 저장소라 시뮬레이터에서 추출한 데이터는 올리지 않았다. 없어도 엔진은 돌지만 아래 기능이 제한된다.

| 파일 (설정 키) | 없을 때 |
|---|---|
| 지형 높이맵 `terrain_local.heightmap` (.npy) | 장애물 상자를 받아도 지형이 `Q_NOT_RECEIVED`로 남아 지도 전체가 J_HOLD. 인식팀 지형 격자(`Msg("terrain", …)`)를 받아야 함 |
| 맵 파일 `shortdist.map`, `longdist.map`, `shortdist2.map`, `config/maps/shortdist2_boxes_ref.json` (`zones.obstacle_offset_by_map`) | 맵을 식별하지 못하고 기본 장애물 보정 2.5 m를 쓰며 사유를 남김 |

필요하면 담당자에게 받아 설정에 적힌 경로(저장소 루트 기준)에 둔다. 설정 파일의 sha256 값과 맞아야 쓴다.

## 시험

```powershell
uv run python -m unittest discover -s tests/threat -t .
```

- `test_threat_v076.py`: 등급 규칙, 보류 조건, 원거리 모래시계, 관찰자 원칙 (평지 가상 지형, 데이터 파일 불필요)
- `test_threat_v077.py`: 얇은 장애물 보완, 장애물 경계 J_HOLD, L2 1.5 s, v0.7.6 설정의 옛 동작
- `test_risk_inputs.py`, `test_mode_quality.py`: 입력 어댑터·품질 판정 (높이맵 시험 1개는 파일이 없으면 건너뜀)

## 알려진 한계

- 인식팀 실제 출력으로 시험하지 않았다. 트랙 형식, 시각 동기, ID 유지, 포구 오차는 미합의다.
- L1 배수 2와 σθ 3°는 시험값·mock 값이며 인식팀 실측 성능이 아니다.
- 등급의 실측 정확도(실제로 맞는지)는 측정하지 못했다.
- 원거리 맵의 적 움직임은 미확정 사양이라 원거리 검증은 보류 중이다.
