# 실험 코드 (운용 코드 아님)

시뮬레이터 실측과 단계별 시험에 쓴 코드다. **`tank_autonomy`의 운용 코드에서 import하지 않는다** (파일을 직접 실행하는 점검용 블록은 예외).
시험용이라 적의 실제 위치를 읽고 시뮬레이터에 직접 명령(사격 포함)을 보낸다. 운용 코드에서는 허용되지 않는 방식이다.

| 폴더 | 내용 |
| --- | --- |
| `sim_measure/` | 속도·포탑·사격 실측, 적 전차 서버 2~4단계 |
| `planning/m1` ~ `planning/m6` | 경로·은폐 단계별 가상 주행(`run_*`, `fast_*`)과 시뮬레이터 서버(`sim_*`) |
| `planning/m5/enemy_m5/` | 팀원의 적 서버 코드를 M5 배치에 맞게 고친 복사본 (바꾼 곳은 파일 맨 위에 적음) |
| `planning/tools/` | 조준·사격하는 적 전차 서버, 실측용 서버 |
| `planning/truth/` | 적 실제값을 읽는 코드 (시험·평가 전용) |

## 준비

모든 명령은 저장소 루트에서 실행한다. 추가 패키지는 `pyproject.toml`을 바꾸지 않고 실행할 때만 붙인다.

```powershell
uv sync --extra tank --extra dev
function exp { uv run --with scipy==1.18.0 --with flask==3.1.3 --with matplotlib==3.11.0 --with requests==2.34.2 --with pandas==3.0.3 --with scikit-image==0.26.0 --with pillow python @args }
```

## 시뮬레이터 없이

```powershell
exp -m experiments.planning.m1.run_stage1        # A* 경로 (맵 데이터 불필요)
exp -m experiments.planning.m2.run_checkpoint    # 진지 선택 (맵 데이터 불필요)
exp -m experiments.planning.m3.run_m3            # 적 시야를 고려한 진지 (맵 데이터 불필요)
exp -m experiments.planning.m4.fast_m4_5         # M4 전체 시나리오 (맵 데이터 필요)
exp -m experiments.planning.m5.lab_run c1 --seeds 10   # M5 경로 방식 비교 (맵 데이터 필요)
```

## 시뮬레이터로

우리 서버는 포트 5000, 적 서버는 포트 5100이다. 적 서버를 먼저 켠다.

| 시험 | 우리 서버 | 적 서버 |
| --- | --- | --- |
| M1 | `exp -m experiments.planning.m1.sim_stage1` | 없음 |
| M2 | `exp -m experiments.planning.m2.sim_stage2_random` | 없음 |
| M3 | `exp -m experiments.planning.m3.sim_stage3 P1` | 우리 서버 화면에 나오는 명령 |
| M4 | `exp -m experiments.planning.m4.sim_stage6 A2` | `exp -m experiments.planning.m4.enemy_m4 A2` |
| M5 | `exp -m experiments.planning.m5.enemy_m5_run --case c1 --drive watch` | 같은 프로그램에서 실행 |
| M6 (다 아는 A\*) | `exp -m experiments.planning.m6.m6_run known` | 없음 |
| M6 (라이다) | `exp -m experiments.planning.m6.m6_run lidar --map NewMap` | 없음 |
| 실측 | `exp experiments/sim_measure/eval/measure.py` | `exp experiments/sim_measure/enemy/enemy_stop.py` |

- M5는 우리 서버와 적 서버가 한 프로그램이다. 시뮬레이터는 Versus 모드, 맵은 `m5_random.map`으로 둔다.
- M5는 `team_risk/` 폴더가 없으면 `--own-risk`를 붙인다. 주행 화면은 http://127.0.0.1:5070 이고 `--no-view`로 끈다.
- M3·M4·M5는 맵 데이터가 필요하다. 목록은 [planning README](../tank_autonomy/decide/planning/README.md)에 있다.
- M4의 `A2` 자리에는 고정 시나리오(`A1`~`A5`, `B1`~`B5`)나 무작위 시작 배치(`R1`~`R10`, `R16`~`R20`) 이름을 넣는다.
- M4에서 적이 실제로 쏘게 하려면 적 서버 창에서 먼저 `$env:M4_FIRE=1`을 실행한다.
- M6는 아래 따로 적은 준비가 필요하다.
- 기록은 `logs/`에 저장된다 (git 제외).
- `fast_m4_5`는 판단에 걸린 실제 시간을 결과에 반영한다. PC가 느리거나 다른 작업과 같이 돌리면 결과가 달라질 수 있다.

### M6 라이다 자율주행

- 시뮬레이터는 일반 모드, `Load Map(NewMap.map)`. LiDAR 설정은 Channel 32, Max Distance 150, Y Position 1.
- 인식팀 라이다 코드(`realmap/`, 저장소에 없음)를 저장소 루트에 두거나 `$env:M6_REALMAP_DIR`로 위치를 알려 준다. 인식팀 코드는 받은 그대로 쓴다.
- 서버가 `/init`에서 `saveLidarData`를 켜고, 인식팀 `Mapper`가 라이다 파일을 읽어 지도를 만든다.
- `--yolo`를 붙이면 시뮬레이터 화면에 인식팀 YOLO 상자(`realmap/assets/best.pt`)를 그린다. 주행 판단에는 쓰지 않는다. `torch`·`ultralytics`가 필요하다 (`--with ultralytics`).
- 다른 맵: `--map <이름> --start x,z --finish x,z`
- 속도 한도를 예전처럼 고정 거리로: `$env:M6_FREE="0"` (고정 거리는 `$env:M6_LIDAR_SEE`, 기본 35 m)
- 주행 화면: http://127.0.0.1:5080 (`/3d`는 3D 화면). 끝난 판 다시 보기: `exp -m experiments.planning.m6.view`
- 맵·모드별 판 요약: `exp -m experiments.planning.m6.m6_summary`
