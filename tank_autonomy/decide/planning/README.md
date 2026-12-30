# 경로·은폐 (C1.05)

격자 A\* 경로 계획과 진지(엄폐 위치) 선택 코드다. 단계별로 만들어 폴더도 단계별로 나뉜다.

| 폴더 | 내용 | 주요 함수 |
| --- | --- | --- |
| `common/` | 격자 지도, A\*, 경로 다듬기, 지형 고도 | `build_grid`, `astar`, `smooth_path` |
| `m2/` | 가장 빨리 도착하는 진지 고르기 | `checkpoint.choose_fastest` |
| `m3/` | 적 시야·노출을 고려한 진지 선택과 경로 | `duel`, `checkpoint_plan` |
| `m4/` | 멈추지 않고 달리면서 진지로 회피 | `evade`, `drive`, `random_start`(무작위 시작 배치) |
| `m5/` | 원거리에서 위험 지도를 보고 경로를 바꾸거나 기다림 | `watcher.GunWatch`, `risk.RiskMap`, `team_risk.TeamRisk` |
| `m6/` | 장애물을 모른 채 라이다 지도만 보고 A\* 를 다시 찍으며 주행 | `nav.make_route`, `nav.blocked_ahead`, `nav.free_ahead` |

## A\* 사용법

```python
from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import load_map
from tank_autonomy.decide.planning.common.smoothing import smooth_path

m = load_map()  # 코드에 들어 있는 시험 지도
grid = build_grid(m)  # 1 m 칸, 장애물 여유 5 m
result = astar(grid, m.start, m.goal, cost_map=None)
waypoints = smooth_path(grid, result.cells, m.start, m.goal)
```

- `cost_map[ix, iz]`에 칸별 위험 점수를 주면 칸 비용이 `거리 × (1 + 위험)`이 된다.
- 좌표는 (x, z) m, 방향은 +z 기준 시계 방향 도(°)다.

## M5 원거리 경로

출발지에서 도착지까지 가면서 적 영역을 피하고, 위험한 칸(L1)을 지나는 시간을 줄인다.

1. 처음 경로는 적 영역에서 보이는 칸을 되도록 피해서 잡는다. 제한 시간은 최단경로 시간의 1.5배다.
2. 적이 보이면 남은 경로 전체의 위험을 확인하고, 위험이 줄어드는 경로가 있으면 바꾼다.
3. 피할 경로가 없으면 위험 구간 앞의 가려진 칸에서 제한 시간 안에서만 기다린다.

| 케이스 | 적 영역 | 상태 |
| --- | --- | --- |
| `c1` | 맵 가운데 원 (반지름 45 m) | 구현 완료 |
| `c2` | 맵 오른쪽 아래 다각형 | 진행 중 |

위험 지도는 두 가지다.

- 위험감지팀의 원거리 위험도 지도 (`team_risk.py`, 시뮬레이터 `watch` 주행의 기본값). 이 브랜치에 코드가 없다. 적 영역을 설정으로 받도록 고친 복사본을 저장소 루트의 `team_risk/`에 두거나 환경 변수 `M5_TEAM_RISK`로 위치를 지정한다.
- 자체 위험 지도 (`risk.py`). 위 폴더가 없어도 `--own-risk`로 쓸 수 있다.

실행 방법은 [실험 코드 README](../../../experiments/README.md)에 있다.

## M6 라이다 자율주행

장애물을 미리 모른 채 출발해서, 인식팀 라이다 지도(1 m 칸: 빈 곳 / 장애물 / 모름)에 나타난 장애물만 보고 경로를 다시 찍으며 도착지까지 간다.
목표는 장애물을 다 아는 A\*(known)와 얼마나 같은 길을, 얼마나 빨리 가는지 비교하는 것이다. M4·M5와 별개 단계다.

1. 처음에는 장애물이 없다고 보고 직선에 가까운 A\* 경로로 출발한다.
2. 라이다 지도가 갱신될 때마다 남은 경로가 새 장애물에 가까워졌는지 본다 (`blocked_ahead`). 가까우면 A\*를 다시 찍는다.
3. 다시 찍을 때 새 경로는 지금 자리가 아니라 차체 방향으로 0.9초 앞(3~16 m) 점에서 시작한다 (`lead_point`). 그 앞은 직선 그대로 둬서 서지 않고 달리며 꺾는다.
4. 속도 한도는 셋 중 가장 낮은 값이다.
   - 남은 경로에서 라이다가 **빈 곳으로 확인한** 거리 안에 설 수 있는 속도 (`free_ahead`, `safe_speed`). 모르는 칸은 비어 있다고 보지 않는다.
   - 언덕 너머처럼 땅이 가려 안 보이는 거리 (`visible_ahead`)
   - 앞 경로의 꺾임을 따라갈 수 있는 속도 (전차 회전 26°/s, 페달을 뗄 때 감속 1.2 m/s²로 계산). 맵마다 정하는 숫자는 없다.
5. YOLO(인식팀 모델)는 시뮬레이터 화면에 상자만 그린다. 경로·속도에는 쓰지 않는다 (인식팀 안내대로 경로 판정은 `grid`만 씀).

| 모드 | 장애물 정보 |
| --- | --- |
| `known` | 맵 파일의 장애물 상자를 처음부터 앎 (비교 기준) |
| `lidar` | 인식팀 라이다 지도만 봄 |

## 시험

```powershell
uv sync --extra tank --extra dev
uv run pytest tests/planning                                      # M1~M3: 추가 준비 없이 실행
uv run --with scipy==1.18.0 --with flask==3.1.3 --with matplotlib==3.11.0 pytest tests/planning   # M4 포함
```

M5 전용 자동 시험은 아직 없다. M6 시험(`test_m6_nav.py`)은 `scipy`만 있으면 맵 데이터 없이 돈다. M4 시험은 추가 패키지와 아래 맵 데이터가 모두 있어야 돌고, 없으면 건너뛴다.

## 맵 데이터 (저장소에 없음)

공개 저장소라 시뮬레이터 맵과 지형 데이터는 올리지 않았다. 담당자에게 받아 저장소 루트의 `data/maps/`에 둔다.
`m5_ballistics.json`만 `data/`에 둔다. 이 파일이 없으면 M4에서 맞춘 기본값을 쓰므로 결과가 달라진다.
같은 결과를 얻으려면 sha256 앞 16자리가 아래와 같아야 한다 (`Get-FileHash <파일>`).

| 파일 | sha256 앞 16자리 |
| --- | --- |
| `m4_near_map.map` | `d6f2ea99bcd6f38e` |
| `m4_near_map_boxes.json` | `819f2ee34cc4e85c` |
| `m4_near_map_checkpoints.json` | `52de8010ac67ce1f` |
| `m4_random.json` | `4aa8783cb0bee1cc` |
| `m4_scenarios.json` | `e6a6deca6f0576db` |
| `near_map.map` | `4db784db9fea5a3c` |
| `near_map_checkpoints.json` | `00b19c889d6d2acc` |
| `terrain/forest_river_dem.asc` | `70490efb1f89febb` |
| `terrain/near_map_start.npy` | `9120791b029bcc68` |
| `terrain/near_map_water.npy` | `5daaf87242fcd036` |
| `m5_random.map` (`c1`, `c2`) | `7272269d8a8bd3da` |
| `m5_far.map` (케이스 없이 실행) | `faf52bb1519d992d` |
| `NewMap.map` (M6) | `a761f32f7cb7c9a5` |
| `../m5_ballistics.json` | `8b06aa712a9d4296` |

## 다른 파트와 아직 연결하지 않은 것

- 입출력이 `common/msgs/`의 Pydantic 모델이 아니다. 메시지 정의가 생기면 바꾼다.
- 위험 점수 지도(C1.04, 2 m 칸)를 `cost_map`(1 m 칸)으로 바꾸는 코드가 없다.
- `m4/`·`m5/`는 `scipy`, M5 실험 코드는 `scikit-image`도 쓰지만 `pyproject.toml`에는 아직 넣지 않았다 (패키지 추가는 팀 공지 필요).
- 변수 이름의 단위 표기와 타입 힌트는 `common/`의 A\* 핵심 함수부터 적용했다.
- M6는 인식팀 라이다 코드(`realmap/`)가 저장소에 없어서 실행할 때 따로 받아 둬야 한다 (실험 코드 README 참고).
- 적의 실제 위치는 쓰지 않는다. 실제값을 읽는 시험 코드는 `experiments/planning/truth/`에 있다.
