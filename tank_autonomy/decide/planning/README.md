# 경로·은폐 (C1.05)

격자 A\* 경로 계획과 진지(엄폐 위치) 선택 코드다. 단계별로 만들어 폴더도 단계별로 나뉜다.

| 폴더 | 내용 | 주요 함수 |
| --- | --- | --- |
| `common/` | 격자 지도, A\*, 경로 다듬기, 지형 고도 | `build_grid`, `astar`, `smooth_path` |
| `m2/` | 가장 빨리 도착하는 진지 고르기 | `checkpoint.choose_fastest` |
| `m3/` | 적 시야·노출을 고려한 진지 선택과 경로 | `duel`, `checkpoint_plan` |
| `m4/` | 멈추지 않고 달리면서 진지로 회피 | `evade`, `drive`, `random_start`(무작위 시작 배치) |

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

## 시험

```powershell
uv sync --extra tank --extra dev
uv run pytest tests/planning                                      # M1~M3: 추가 준비 없이 실행
uv run --with scipy==1.18.0 --with flask==3.1.3 --with matplotlib==3.11.0 pytest tests/planning   # M4 포함
```

M4 시험은 추가 패키지와 아래 맵 데이터가 모두 있어야 돌고, 없으면 건너뛴다.

## 맵 데이터 (저장소에 없음)

공개 저장소라 시뮬레이터 맵과 지형 데이터는 올리지 않았다. 담당자에게 받아 저장소 루트의 `data/maps/`에 둔다.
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

## 다른 파트와 아직 연결하지 않은 것

- 입출력이 `common/msgs/`의 Pydantic 모델이 아니다. 메시지 정의가 생기면 바꾼다.
- 위험 점수 지도(C1.04, 2 m 칸)를 `cost_map`(1 m 칸)으로 바꾸는 코드가 없다.
- `m4/`는 `scipy`를 쓰지만 `pyproject.toml`에는 아직 넣지 않았다 (패키지 추가는 팀 공지 필요).
- 변수 이름의 단위 표기와 타입 힌트는 `common/`의 A\* 핵심 함수부터 적용했다.
- 적의 실제 위치는 쓰지 않는다. 실제값을 읽는 시험 코드는 `experiments/planning/truth/`에 있다.
