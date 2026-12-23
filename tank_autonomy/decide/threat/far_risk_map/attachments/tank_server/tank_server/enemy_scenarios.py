"""
시나리오별 적 전차 서버 (Tank Challenge)

  python server_far.py           장거리: 적이 x 0~100, z 0~150 구역 안을 돌아다니고 포탑을 좌우로 계속 돌림
  python server_close_aim.py     단거리 1: 아군이 TRIGGER_DIST 안이면 계속 기동, 포탑은 계속 아군을 겨눔
  python server_close_noaim.py   단거리 2: 아군이 TRIGGER_DIST 안이면 계속 기동, 포탑·이동 방향 모두 아군을 향하지 않음
  (또는 python enemy_scenarios.py --scenario far|close_aim|close_noaim)

공통
  - 시작하면 적이 제자리에서 D 키·E 키를 잠깐 눌러 회전 방향과 포탑 각도 규칙을 스스로 확인 (앞뒤로 움직이지 않음)
  - 매 /info 를 truth.csv 로 저장 (적 위치·차체·포탑 방향, 아군 위치, 거리, 포탑-아군 각도 차, 기동 여부)
  - 적 높이가 비정상(맵 밖 추락)이면 기록 중단
  - 우리 전차: 장거리는 제자리, 단거리는 적 쪽으로 다가가다 PLAYER_STOP_DIST 에서 멈춤 (PLAYER_MODE 로 변경)
하나의 프로그램이 두 서버를 띄웁니다.
  - 포트 5000: 우리 전차 서버 (/init, /start, /info, /get_action ...)  → 우리 전차는 제자리 대기
  - 포트 5100: 적 전차 서버 (/get_action)                               → 적이 맵을 돌아다님

데이터는 어디서 오나 (= "어떤 API로 받는가")
  시뮬레이터가 약 0.5초마다 우리 서버의 POST /info 로 상태를 보냅니다. 그 안에
    time        : 시뮬레이터 시각 (초)        → 목격 시각
    enemyPos    : {x, y, z} 적 위치 (y = 높이) → 적의 위치 (평면 좌표는 x, z)
    enemyBodyX  : 적 차체 방향 (도, 0°=+z, 시계방향 +)  → 차체 방향
                  (이름이 BodyX 지만 실제로는 수평 회전각. playerBodyX 가 카메라 회전 y 값과 같음)
    enemySpeed  : 적 속력 (참고용)
  가 들어 있습니다. 이 서버는 매 /info 를 정답 경로(truth.csv)로 저장하고,
  시뮬레이터 시각 10초마다 한 번씩만 "목격"으로 뽑아 칼만 필터에 넣습니다.

결과 (logs/run_날짜_시각/)
  truth.csv        매 /info 의 적 실제 위치 (성능평가 정답)
  observations.csv 10초마다의 목격 (목격 시각, 위치, 차체 방향, 속력)
  predictions.csv  목격마다 미래 시각별 예측 위치 + 공분산 + 95% 반경
  first_info.json  첫 /info 원본 (필드 확인용)

실행
  pip install flask numpy
  python enemy_server.py
  시뮬레이터 설정은 README.md 참고. 중지: Ctrl+C → python evaluate.py 로 성능평가
"""

import csv
import json
import logging
import math
import os
import random
import threading
import time
from datetime import datetime

from flask import Flask, jsonify, request
from werkzeug.serving import make_server

from kalman_predictor import EnemyKF
from particle_predictor import ParticlePredictor

# =============================================================================
# 설정
# =============================================================================
PLAYER_PORT = int(os.environ.get("TANK_PLAYER_PORT", 5000))
ENEMY_PORT = int(os.environ.get("TANK_ENEMY_PORT", 5100))

OBS_INTERVAL = 10.0               # 목격 간격 (시뮬레이터 시각, 초)
PRED_HORIZONS = [1, 2, 3, 5, 7, 10, 15, 20, 30]   # 목격 후 몇 초 뒤를 예측할지

# 적 이동 범위 (x_min, x_max, z_min, z_max). 예측 모델들도 같은 값을 씀 (area.py)
from area import AREA, MAP        # noqa: E402
DRIVE_AREA = AREA                 # 장거리 적이 실제로 다니는 범위 (x_min, x_max, z_min, z_max) = 빨간 구역 전체.
                                  # (2026-12-16) 왼쪽 능선(x 0~25) 제외 규칙 삭제 → 능선 아래쪽도 다님
TARGET_MARGIN = 12.0              # 목표 지점은 구역 경계(x=100, z=150)에서 이만큼 안쪽에서 뽑음
MAP_EDGE_MARGIN = 12.0            # 구역 경계가 맵 끝(x=0, z=0)인 쪽 목표 여유
MIN_TARGET_DIST = 30.0            # 새 목표는 되도록 지금 위치에서 이만큼 이상 떨어진 칸에서 뽑음
ARRIVE_DIST = 12.0                # 최종 목표에 이만큼 가까워지면 도착으로 봄 (회전 반경보다 커야 목표 주위를 맴돌지 않음)
WP_ARRIVE = 8.0                   # 경로 중간 지점은 이만큼 가까워지면 다음 지점으로
SLOW_NEAR = 25.0                  # 목표가 이 거리 안인데 방향이 30° 넘게 틀어져 있으면 감속해서 회전
MAP_FILE = "longdist.map"         # 장거리 맵 장애물 목록 (.map). 목표·경로를 장애물에서 떨어뜨림. 없으면 무시
CLOSE_MAP_FILE = "shortdist.map"  # 단거리 맵 장애물 목록 (2026-12-16 받은 파일: 나무 26개, 바위 29개)
DEM_FILE = "dem/dem.asc"          # 지형 높이 (ESRI ASCII). 경사·물·능선을 피하는 데 씀. 없으면 지형 고려 안 함
FAR_USE_TERRAIN = False           # 장거리: True 면 급경사·능선 위를 피함 / False(기본, 2026-12-16 요청) 면 높낮이와 상관없이 구역 전체를 고르게 돎
                                  #   (DEM 은 시작 높이·추락 판정·단거리 물/급경사 회피에는 계속 씀)
WATER_Y = 6.0                     # 높이가 이보다 낮으면 물(강·연못)로 봄 (스크린샷 강·연못 가장자리와 DEM 비교: 5.5~6)
SLOPE_HARD = 25.0                 # 경사가 이보다 가파른 곳(차체 반경 안 최대값)은 지나가지 않음 (능선 옆면)
CLOSE_SLOPE_HARD = 35.0           # 단거리: 이보다 가파른 곳(강가 절벽 등)만 피함. 능선 옆면(20~31°)은 넘어감
SLOPE_SOFT = 15.0                 # 경사가 이보다 가파르면 되도록 돌아감 (경로 비용)
TARGET_SLOPE = 14.0               # 목표 지점은 반경 3m 안 최대 경사가 이 이하인 곳 (능선 옆면에 목표를 두지 않음)
RIDGE_REL = 5.0                   # 장거리: 주변(반경 RIDGE_R) 가장 낮은 땅보다 이만큼 넘게 높은 곳 = 능선 위 → 목표로 안 쓰고 경로도 되도록 피함
RIDGE_R = 25.0                    #   (능선 꼭대기 15~17m, 양쪽 발치 8~10m). None 으로 두면 능선 위도 다님
OBSTACLE_CLEAR = 5.0              # 목표 지점은 장애물에서 이만큼 떨어진 곳
PATH_CLEAR = 4.0                  # 경로(직선 구간)는 장애물에서 이만큼 이상 떨어져 지나감
PLAN_RES = 2.0                    # 경로 탐색 격자 크기 (m). 나무 띠를 돌아가거나 틈으로 지나가는 경로를 찾음
PLAN_CLEAR = 6.0                  # 경로 탐색 때 장애물에서 이만큼 안쪽 칸은 못 지나가는 칸으로 봄
COVER_CELL = 25.0                 # 구역을 이 크기 칸으로 나눠 칸마다 머문 시간을 셈 → 덜 간 칸을 목표로 골라 구역 전체를 고르게 돎
COVER_TAU = 0.3                   # 칸 고르기 무작위성: 머문 시간 차이가 (평균 × 이 값)만큼 나면 뽑힐 확률 e배 차이. 작을수록 엄격하게 고르게
MAP_EDGE_GUARD = 8.0              # 맵 끝(x=0, z=0) 쪽 경계는 이 거리 안에서 바깥을 향하면 제자리 회전으로 안쪽으로 돌림
EDGE_GUARD = 10.0                 # 경계에서 이 거리 안쪽부터 바깥을 향해 달리면 미리 안쪽으로 돌림
                                  # (z=0 은 맵 끝이라 넘어가면 맵 밖으로 떨어짐: 2026-12-15 로그 572초)
FALL_Y = 3.0                      # 적 높이(y)가 이보다 낮으면 맵 밖으로 떨어진 것으로 보고 기록·목격 중단 (평지 y ≈ 8.6)
                                  # DEM 이 있으면 대신 '그 자리 땅 높이 - FALL_DROP' 보다 낮을 때 (강바닥 높이 0.2~3 이라 고정값은 오판)
FALL_DROP = 3.0
ENEMY_START = (80.0, 77.0)        # 장거리 적 시작 위치 (x, z): 주변 12m 안에 장애물 없고 반경 6m 경사 5° 미만 (예전 (45, 95)는 능선 옆면 경사 25°)
PLAYER_START = (160.0, 80.0)      # 장거리 우리 전차 시작 위치 (x, z): 적 구역(x 0~100) 밖 동쪽, 집들(x 174~191) 앞 빈 땅
PLAYER_START_Y = 14.0             # 우리 전차 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
START_Y = 12.0                    # 장거리 적 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
                                  # 땅보다 조금 높게 (낮으면 땅속에 박혀 맵 밖으로 떨어질 수 있음). 맵을 바꾸면 다시 확인
ENEMY_TRACKING = False            # True 면 시뮬레이터 내장 추격이 켜져 적 서버 대신 움직일 수 있음
                                  # 적이 아예 안 움직이면 True 로 바꿔 보세요 (README 참고)

ENEMY_SPEED = 0.6                 # 적 전진 weight (0.1~1.0)
TURN_GAIN_DEG = 90.0              # 방향 오차가 이 각도일 때 회전 weight 1.0
FOLLOW_TURN_GAIN_DEG = 45.0       # 장거리 경로 따라가기: 방향 오차가 이 각도면 회전 weight 1.0 (경로를 바짝 따라감)
AVOID_DIST = 8.0                  # 장거리: 앞쪽 이 거리 안 장애물(나무·벽)은 옆으로 비켜 감
PIVOT_DEG = 60.0                  # 장거리: 목표 방향과 이 각도 넘게 틀어져 있으면 제자리 회전
BEHAVIOR_SEC = (40.0, 90.0)       # 이 시간마다 적 행동을 바꿈 (초)
BEHAVIORS = {                     # 행동: 뽑힐 비율
    "patrol": 1,                  # 정해진 4개 지점을 순서대로 돎 (규칙적인 경로)
    "wander": 1,                  # 무작위 목표 지점으로 이동, 도착하면 새 목표
    "stop_go": 1,                 # wander + 가끔 3~8초 정지 (매복·관측 흉내)
}

# ---------------------------------------------------------------- 시나리오 설정
SCENARIO = "far"                  # far / close_aim / close_noaim (실행 파일이나 --scenario 로 정해짐)

# 포탑
TURRET_GAIN_DEG = 30.0            # 포탑 각도 오차가 이만큼이면 회전 weight 1.0
TURRET_DEADBAND = 2.0             # 이 각도 안이면 포탑을 돌리지 않음
TURRET_OFFSET = 0.0               # enemyTurretX 에 더할 보정각(도). 로그의 '포탑-아군 각'은 0° 근처인데 화면에선 반대를 겨누면 180.0
TURRET_ANGLE_MODE = "world"       # enemyTurretX 해석: "world" = 월드 방위 (시뮬레이터 화면 Turret X 와 같음, 2026-12-15 화면으로 확인)
                                  # "relative" = 차체 기준 / "auto" = 시작 보정에서 자동 판정 (판정이 실행마다 달라질 수 있음)
TURRET_SELF_CHECK = True          # 포탑을 돌리는데 2초 동안 오차가 줄지 않으면 E/Q 방향을 자동으로 뒤집음
SWEEP_DEG = 60.0                  # 장거리: 포탑이 차체 정면 기준 좌우로 이만큼씩 왕복 (도)
SWEEP_PERIOD = 10.0               # 장거리: 좌→우→좌 한 번 왕복하는 시간 (초)

# 단거리
CLOSE_ENEMY_START = (61.0, 190.0)  # 단거리 적 시작 위치 (x, z). 2026-12-16 스크린샷 파란 표시 (능선 북쪽 끝, 땅 높이 9.6, 경사 약 20~25°)
                                  #   shortdist.map 에서 가장 가까운 장애물 20m (나무 띠 x 36~75, z 188~214). 예전 값 (55.0, 45.0)
CLOSE_START_Y = 13.2              # 그 위치의 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
CLOSE_PLAYER_START = (200.0, 100.0)  # 단거리 우리 전차 시작 위치 (x, z). 장애물 12m 밖, 경사 6° 미만, 높이 7.0 (예전 (215, 110)은 강가 높이 5.9 = 물)
CLOSE_PLAYER_START_Y = 14.0       # 우리 전차 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
TRIGGER_DIST = 150.0              # 아군이 이 거리(m) 안이면 적이 계속 기동, 밖이면 정지 (다시 들어오면 다시 기동)
CLOSE_WAYPOINTS = None            # 기동 경로 [(x, z), ...] 를 직접 정하려면 입력. None 이면 아래 규칙으로 자동
AIM_STOP_DIST = 40.0              # 단거리 1: 아군 쪽으로 다가가다 이 거리(m)에서 정지
PASS_DIST = 60.0                  # 단거리 2: 아군 방향과 비스듬히(60~120°) 이만큼 이동, 끝나면 새 경로로 계속 (아군이 TRIGGER_DIST 안일 때)
EDGE_MARGIN = 15.0                # 단거리 2: 맵 가장자리에서 이만큼 떨어진 곳까지만 이동 (맵 밖 추락 방지)
CLOSE_SPEED = 0.5                 # 단거리 적 전진 weight
NOAIM_MIN_DEG = 45.0              # 단거리 2: 포탑·이동 방향이 아군 방향과 최소 이 각도 이상 벗어나야 함 (점검용)

# 우리 전차 (시험용 자동 조종)
PLAYER_MODE = "manual"            # "manual" = 키보드로 직접 조작 (서버는 명령을 보내지 않음)
                                  # None = 시나리오 기본 (far: stay, close: approach) / "stay" / "approach" / "route"
PLAYER_ROUTE = []                 # PLAYER_MODE = "route" 일 때 지나갈 지점 [(x, z), ...]
PLAYER_SPEED = 0.4                # 우리 전차 전진 weight
PLAYER_STOP_DIST = 80.0           # approach: 적과 이 거리까지 다가가면 멈춤

STATUS_EVERY_SEC = 30
LOG_ROOT = "logs"

# 실행 파일(server_*.py)이 정한 시나리오 또는 --scenario 인자
import sys  # noqa: E402
SCENARIO = os.environ.get("TANK_SCENARIO", SCENARIO)
if "--scenario" in sys.argv:
    SCENARIO = sys.argv[sys.argv.index("--scenario") + 1]
if SCENARIO not in ("far", "close_aim", "close_noaim"):
    raise SystemExit(f"알 수 없는 시나리오: {SCENARIO} (far / close_aim / close_noaim)")
STATUS_EVERY_SEC = 30 if SCENARIO == "far" else 5

# =============================================================================
logging.getLogger("werkzeug").setLevel(logging.ERROR)
RUN_DIR = os.path.join(LOG_ROOT, f"{SCENARIO}_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
os.makedirs(RUN_DIR, exist_ok=True)


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def bearing(src, dst):
    """src→dst 방향 (도). 0° = +z, 시계방향(+x 쪽)이 + (차체 방향 규칙과 같음)."""
    return math.degrees(math.atan2(dst[0] - src[0], dst[1] - src[1]))


def dist2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def load_obstacles(path):
    if not path:
        return []
    if not os.path.isabs(path):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), path)
    if not os.path.exists(path):
        print(f"[장애물] {path} 없음 → 장애물 고려 안 함")
        return []
    with open(path, encoding="utf-8") as f:
        obs = [(o["position"]["x"], o["position"]["z"]) for o in json.load(f).get("obstacles", [])]
    print(f"[장애물] {os.path.basename(path)} 에서 {len(obs)}개 읽음 (목표·경로를 장애물에서 떨어뜨림)")
    return obs


OBSTACLES = load_obstacles(MAP_FILE if SCENARIO == "far" else CLOSE_MAP_FILE)
from terrain import load_terrain   # noqa: E402
TERRAIN = load_terrain(DEM_FILE, WATER_Y)
FAR_TERRAIN = TERRAIN if FAR_USE_TERRAIN else None   # 장거리 경로·목표에 쓰는 지형 (끄면 높낮이 무시)


def ground_y(x, z, default):
    """(x, z) 땅 높이 + 1m (시작 위치 높이). DEM 이 없으면 default."""
    return round(TERRAIN.height(x, z) + 1.0, 1) if TERRAIN else default


# 시작 높이: DEM 이 있으면 그 자리 땅 높이 + 1m 로 자동 (예전 값은 나무 밑동 높이 기준 추정이라 2~5m 떠서 떨어졌음)
START_Y = ground_y(*ENEMY_START, START_Y)
PLAYER_START_Y = ground_y(*PLAYER_START, PLAYER_START_Y) if PLAYER_START else PLAYER_START_Y
CLOSE_START_Y = ground_y(*CLOSE_ENEMY_START, CLOSE_START_Y) if CLOSE_ENEMY_START else CLOSE_START_Y
CLOSE_PLAYER_START_Y = ground_y(*CLOSE_PLAYER_START, CLOSE_PLAYER_START_Y) if CLOSE_PLAYER_START else CLOSE_PLAYER_START_Y


def terrain_bad(x, z, r=2.0, slope_max=None):
    """물이거나 급경사(SLOPE_HARD 초과)거나 맵 밖이면 이유 문자열, 괜찮으면 None."""
    if not (MAP[0] <= x <= MAP[1] and MAP[2] <= z <= MAP[3]):
        return "맵 밖"
    if TERRAIN is None:
        return None
    if TERRAIN.is_water(x, z, r):
        return "물"
    if TERRAIN.max_slope(x, z, r) > (SLOPE_HARD if slope_max is None else slope_max):
        return "급경사"
    return None


def _seg_dist(p, a, b):
    ax, az, bx, bz = a[0], a[1], b[0], b[1]
    dx, dz = bx - ax, bz - az
    L2 = dx * dx + dz * dz
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - az) * dz) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (az + t * dz))


def _clear_at(p):
    return min((dist2d(p, o) for o in OBSTACLES), default=99.0)


def line_clear(a, b, clear=PATH_CLEAR, pen_lim=None):
    """a→b 직선이 모든 장애물에서 clear 이상 떨어져 지나가고, 지나가지 못하는 지형(물·급경사) 칸을 안 지나면 True.
    pen_lim 이 있으면 지형 비용(경사·능선)이 그보다 큰 칸도 안 지나야 True (장거리 구역 안만 검사)."""
    if not all(_seg_dist(o, a, b) >= clear for o in OBSTACLES):
        return False
    if not TERR_HARD and not TERR_PEN:
        return True
    n = max(1, int(dist2d(a, b) / (PLAN_RES / 2)))
    for k in range(n + 1):
        t = k / n
        p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if not in_area(p[0], p[1]):
            continue
        c = _xy_cell(p)
        if c in TERR_HARD and dist2d(p, a) > 4.0:     # 출발점 근처는 봐줌 (경사면에 서 있어도 빠져나오게)
            return False
        if pen_lim is not None and TERR_PEN.get(c, 0.0) > pen_lim + 1e-6 and dist2d(p, a) > 4.0:
            return False
    return True


def _map_side():
    """구역의 네 변 (x_min, x_max, z_min, z_max) 이 맵 끝인지."""
    return (DRIVE_AREA[0] <= MAP[0] + 1, DRIVE_AREA[1] >= MAP[1] - 1, DRIVE_AREA[2] <= MAP[2] + 1, DRIVE_AREA[3] >= MAP[3] - 1)


def _side_vals(map_v, area_v):
    return [map_v if m else area_v for m in _map_side()]


def _pick_box():
    m = _side_vals(MAP_EDGE_MARGIN, TARGET_MARGIN)
    return (DRIVE_AREA[0] + m[0], DRIVE_AREA[1] - m[1], DRIVE_AREA[2] + m[2], DRIVE_AREA[3] - m[3])


def _edge_dist(x, z):
    """경계까지 거리를 '경계 여유'로 나눈 값이 가장 작은 변의 (거리, 여유)."""
    g = _side_vals(MAP_EDGE_GUARD, EDGE_GUARD)
    d = (x - DRIVE_AREA[0], DRIVE_AREA[1] - x, z - DRIVE_AREA[2], DRIVE_AREA[3] - z)
    return min(zip(d, g), key=lambda t: t[0] / t[1])


# ---------------------------------------------------------------- 경로 탐색 (A*)
# 구역을 PLAN_RES 격자로 나누고 칸마다 장애물·경계까지 거리를 미리 구해 둠.
#   - 장애물에서 PLAN_HARD 안쪽 칸: 못 지나감 (지금 위치 근처는 예외: 나무 옆에서 출발해도 빠져나올 수 있게)
#   - 장애물에서 PLAN_CLEAR 안쪽, 경계에서 EDGE_GUARD 안쪽 칸: 지나갈 수는 있지만 비용을 크게 줘서 되도록 피함
# 최단 경로를 찾은 뒤 장애물에 안 걸리는 직선 구간으로 줄여 경유지 몇 개로 만듦.
# → 나무 띠 건너편(능선 쪽·북서쪽)도 띠를 돌아가거나 틈으로 지나서 갈 수 있음.
PLAN_HARD = 3.0                   # 장애물에서 이만큼 안쪽 칸은 경로로 쓰지 않음
_PNX = int(round((DRIVE_AREA[1] - DRIVE_AREA[0]) / PLAN_RES))
_PNZ = int(round((DRIVE_AREA[3] - DRIVE_AREA[2]) / PLAN_RES))


def _cell_xy(i, j):
    return (DRIVE_AREA[0] + (i + 0.5) * PLAN_RES, DRIVE_AREA[2] + (j + 0.5) * PLAN_RES)


def _xy_cell(p):
    i = int((p[0] - DRIVE_AREA[0]) / PLAN_RES)
    j = int((p[1] - DRIVE_AREA[2]) / PLAN_RES)
    return (min(max(i, 0), _PNX - 1), min(max(j, 0), _PNZ - 1))


def _build_cost():
    """칸별: 못 지나가는 칸(HARD = 장애물 PLAN_HARD 안쪽 + 물·급경사), 추가 비용(EXTRA = 장애물·경계·경사·능선),
    지형만의 HARD/비용(TERR_HARD/TERR_PEN: 직선 구간 검사용)."""
    hard, extra, thard, tpen = set(), {}, set(), {}
    for i in range(_PNX):
        for j in range(_PNZ):
            x, z = _cell_xy(i, j)
            d = _clear_at((x, z))
            edge, g = _edge_dist(x, z)
            if edge < 3.0:
                hard.add((i, j))                    # 경계 3m 안은 경로로 안 씀
            if d < PLAN_HARD:
                hard.add((i, j))
            pen = 0.0
            if d < PLAN_CLEAR:
                pen += 4.0 * (PLAN_CLEAR - d) / PLAN_CLEAR + 1.0
            if edge < g:
                pen += 2.0 * (g - edge) / g + 0.5
            if FAR_TERRAIN is not None:
                if terrain_bad(x, z) is not None:
                    hard.add((i, j))
                    thard.add((i, j))
                tp = 0.0
                sl = TERRAIN.max_slope(x, z, 2.0)
                if sl > SLOPE_SOFT:
                    tp += 4.0 * (sl - SLOPE_SOFT) / (SLOPE_HARD - SLOPE_SOFT)
                if _on_ridge(i, j):
                    tp += 2.0
                if tp:
                    tpen[(i, j)] = tp
                    pen += tp
            if pen:
                extra[(i, j)] = pen
    return hard, extra, thard, tpen


def _build_rel():
    """칸별 '주변 RIDGE_R 안 가장 낮은 땅보다 얼마나 높은지' (능선 판정용)."""
    if FAR_TERRAIN is None or RIDGE_REL is None:
        return None
    import numpy as np
    hh = np.array([[TERRAIN.height(*_cell_xy(i, j)) for j in range(_PNZ)] for i in range(_PNX)])
    k = int(RIDGE_R / PLAN_RES)
    rel = np.zeros_like(hh)
    for i in range(_PNX):
        for j in range(_PNZ):
            rel[i, j] = hh[i, j] - hh[max(i - k, 0):i + k + 1, max(j - k, 0):j + k + 1].min()
    return rel


REL = _build_rel()


def _on_ridge(i, j):
    return REL is not None and REL[i, j] > RIDGE_REL


TERR_HARD, TERR_PEN = set(), {}
HARD, EXTRA, TERR_HARD, TERR_PEN = _build_cost()


def plan_path(src, dst):
    """src→dst 경유지 목록 [(x, z), ..., dst]. 길이 없으면 None."""
    import heapq
    s, g = _xy_cell(src), _xy_cell(dst)
    if g in HARD:
        return None
    if line_clear(src, dst, pen_lim=max(TERR_PEN.get(s, 0.0), TERR_PEN.get(g, 0.0))):
        return [dst]
    openq = [(0.0, s)]
    cost = {s: 0.0}
    prev = {}
    while openq:
        _, c = heapq.heappop(openq)
        if c == g:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                n = (c[0] + di, c[1] + dj)
                if not (0 <= n[0] < _PNX and 0 <= n[1] < _PNZ):
                    continue
                if n in HARD and dist2d(_cell_xy(*n), src) > 5.0:
                    continue
                nc = cost[c] + (1.4142 if di and dj else 1.0) * (1.0 + EXTRA.get(n, 0.0))
                if nc < cost.get(n, 1e18):
                    cost[n] = nc
                    prev[n] = c
                    heapq.heappush(openq, (nc + math.hypot(n[0] - g[0], n[1] - g[1]), n))
    if g not in cost:
        return None
    cells = [g]
    while cells[-1] != s:
        cells.append(prev[cells[-1]])
    cells = cells[::-1][1:]
    pts = [_cell_xy(*c) for c in cells[:-1]] + [dst]
    pens = [TERR_PEN.get(c, 0.0) for c in cells]
    out, cur, k = [], src, 0              # 직선으로 갈 수 있는 가장 먼 점까지 건너뛰어 경유지를 줄임
    cur_pen = TERR_PEN.get(s, 0.0)        # (A* 경로가 지난 칸보다 가파른·높은 곳을 가로지르지 않는 범위에서)
    while k < len(pts):
        far = k
        for m in range(len(pts) - 1, k, -1):
            if line_clear(cur, pts[m], pen_lim=max([cur_pen] + pens[k:m + 1])):
                far = m
                break
        out.append(pts[far])
        cur, cur_pen, k = pts[far], pens[far], far + 1
    return out


def path_len(src, path):
    tot, cur = 0.0, src
    for p in path:
        tot += dist2d(cur, p)
        cur = p
    return tot


# ---------------------------------------------------------------- 구역 고르게 돌기
# 구역을 COVER_CELL 칸으로 나눠 칸마다 머문 시간을 누적. 새 목표는 덜 머문 칸일수록 잘 뽑힘.
_CNX = max(1, int(round((DRIVE_AREA[1] - DRIVE_AREA[0]) / COVER_CELL)))
_CNZ = max(1, int(round((DRIVE_AREA[3] - DRIVE_AREA[2]) / COVER_CELL)))
COVER = [[0.0] * _CNZ for _ in range(_CNX)]   # COVER[i][j] = 칸 (i, j) 에 머문 시간 (초)


def _cover_cell(p):
    i = int((p[0] - DRIVE_AREA[0]) / (DRIVE_AREA[1] - DRIVE_AREA[0]) * _CNX)
    j = int((p[1] - DRIVE_AREA[2]) / (DRIVE_AREA[3] - DRIVE_AREA[2]) * _CNZ)
    return (min(max(i, 0), _CNX - 1), min(max(j, 0), _CNZ - 1))


def cover_add(p, dt):
    if in_area(p[0], p[1]):
        i, j = _cover_cell(p)
        COVER[i][j] += dt


def _target_cells():
    """목표로 쓸 수 있는 칸 (PLAN_RES 격자): 지나갈 수 있고, 장애물에서 OBSTACLE_CLEAR 이상, 경계에서 TARGET_MARGIN 안쪽,
    반경 4m 경사 TARGET_SLOPE 이하, 능선 위가 아님(RIDGE_REL), 그리고 시작 위치에서 이어진 땅. → 덮기 칸별 목록."""
    from collections import deque
    s0 = _xy_cell(ENEMY_START)
    seen, q = {s0}, deque([s0])                    # 시작 위치에서 지나갈 수 있는 칸으로 이어진 영역
    while q:
        c = q.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (c[0] + di, c[1] + dj)
            if 0 <= n[0] < _PNX and 0 <= n[1] < _PNZ and n not in seen and n not in HARD:
                seen.add(n)
                q.append(n)
    pb = _pick_box()
    out = {}
    for c in seen:
        x, z = _cell_xy(*c)
        if not (pb[0] <= x <= pb[1] and pb[2] <= z <= pb[3]) or _clear_at((x, z)) < OBSTACLE_CLEAR:
            continue
        if FAR_TERRAIN is not None:
            if TERRAIN.max_slope(x, z, 3.0) > TARGET_SLOPE or terrain_bad(x, z, 3.0) is not None:
                continue
            if _on_ridge(*c):
                continue
        out.setdefault(_cover_cell((x, z)), []).append((x, z))
    return {k: v for k, v in out.items() if len(v) >= 6}   # 목표 자리가 24m² 도 안 되는 칸은 뺌


TARGETS = _target_cells()          # {덮기 칸: [목표 후보 (x, z), ...]}
_TN = sum(len(v) for v in TARGETS.values()) / max(len(TARGETS), 1)


def _norm_visits(extra=None):
    """칸별 머문 시간을 그 칸의 목표 가능 면적으로 나눈 값 (경사·나무로 일부만 다닐 수 있는 칸은 그만큼 덜 머물러도 됨)."""
    extra = extra or {}
    return {k: (COVER[k[0]][k[1]] + extra.get(k, 0.0)) / (len(v) / _TN) for k, v in TARGETS.items()}


def cover_text():
    tot = sum(map(sum, COVER))
    if tot <= 0 or not TARGETS:
        return "칸별 시간 -"
    share = {k: 100.0 * COVER[k[0]][k[1]] / tot for k in TARGETS}
    empty = sum(1 for v in share.values() if v < 1.0)
    return (f"칸별 시간 최소 {min(share.values()):.0f}% / 최대 {max(share.values()):.0f}% "
            f"(다닐 수 있는 칸 {len(share)}개 중 1% 미만 {empty})")


def rand_point(src=None, box=None):
    """목표 후보 중 무작위 한 곳 (후보가 없으면 구역 안 아무 곳)."""
    allp = [p for v in TARGETS.values() for p in v]
    if allp:
        p = random.choice(allp)
    else:
        bx = box or _pick_box()
        p = (random.uniform(bx[0], bx[1]), random.uniform(bx[2], bx[3]))
    j = PLAN_RES / 2
    return (p[0] + random.uniform(-j, j), p[1] + random.uniform(-j, j))


def pick_goal(src, extra=None):
    """덜 머문 칸에서 목표를 뽑고 src 에서 가는 경로를 찾음 → (목표, 경로). extra: 앞으로 갈 예정인 칸 {(i,j): 초}."""
    vis = _norm_visits(extra)
    here = _cover_cell(src) if src else None
    cand = []
    if vis:
        vmin = min(vis.values())
        tau = max(10.0, COVER_TAU * sum(vis.values()) / len(vis))
        for k, v in vis.items():
            w = math.exp(-(v - vmin) / tau)
            pts = TARGETS[k]
            if k == here:
                w *= 0.05
            elif src and min(dist2d(src, q) for q in pts) < MIN_TARGET_DIST:
                w *= 0.3
            cand.append((w, pts))
    for _ in range(8):
        if not cand:
            break
        k = random.choices(range(len(cand)), weights=[c[0] for c in cand])[0]
        w, pts = cand.pop(k)
        q = random.choice(pts)
        j = PLAN_RES / 2
        p = (q[0] + random.uniform(-j, j), q[1] + random.uniform(-j, j))
        path = plan_path(src, p) if src else [p]
        if path:
            return p, path
    p = rand_point()
    return p, (plan_path(src, p) if src else None) or [p]


def near_edge_outward(x, z, heading):
    """경계 EDGE_GUARD(맵 끝 쪽은 MAP_EDGE_GUARD) 안쪽에서 바깥 쪽으로 향하고 있으면 True."""
    if heading is None:
        return False
    dx, dz = math.sin(math.radians(heading)), math.cos(math.radians(heading))
    g = _side_vals(MAP_EDGE_GUARD, EDGE_GUARD)
    A = DRIVE_AREA
    return ((x < A[0] + g[0] and dx < -0.2) or (x > A[1] - g[1] and dx > 0.2) or
            (z < A[2] + g[2] and dz < -0.2) or (z > A[3] - g[3] and dz > 0.2))


def in_area(x, z, tol=0.0):
    return AREA[0] - tol <= x <= AREA[1] + tol and AREA[2] - tol <= z <= AREA[3] + tol


def _f(v, nd=3):
    try:
        return round(float(v), nd)
    except (TypeError, ValueError):
        return None


def open_csv(name, fields):
    f = open(os.path.join(RUN_DIR, name), "w", newline="", encoding="utf-8")
    w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
    w.writeheader()
    return f, w


TRUTH_F, TRUTH_W = open_csv("truth.csv", [
    "segment", "sim_time", "wall_time", "enemy_x", "enemy_y", "enemy_z",
    "enemy_heading", "enemy_speed", "player_x", "player_z", "behavior",
    "scenario", "enemy_turret_raw", "enemy_turret_world", "player_heading", "dist_to_player",
    "aim_err", "move_err", "triggered"])
OBS_F, OBS_W = open_csv("observations.csv", [
    "segment", "obs_idx", "t", "x", "z", "heading", "speed"])
PRED_F, PRED_W = open_csv("predictions.csv", [
    "segment", "obs_idx", "obs_t", "dt", "t", "x", "z",
    "cov_xx", "cov_xz", "cov_zz", "radius95"])
PRED_PF_F, PRED_PF_W = open_csv("predictions_particle.csv", [     # 파티클 필터 예측 (칼만은 predictions.csv)
    "segment", "obs_idx", "obs_t", "dt", "t", "x", "z",
    "cov_xx", "cov_xz", "cov_zz", "radius95"])


# =============================================================================
# 상태
# =============================================================================
class Driver:
    """적 전차 조종 상태 (최근 위치, D 키 방향 보정, 끼임 복구)."""
    def __init__(self):
        self.hist = []            # [(wall_t, x, z)]
        self.d_sign = None        # D 키가 시계방향이면 +1
        self.calib_t0 = None
        self.calib_h0 = None
        self.recover_until = 0.0
        self.recover_turn = "D"
        self.t0 = time.time()
        self.fwd_since = None      # 전진 명령을 계속 내린 시작 시각 (끼임 복구 판단용)
        self.calib = {}            # 제자리 보정 중간값

    def add(self, now, x, z):
        self.hist.append((now, x, z))
        if len(self.hist) > 300:
            self.hist = self.hist[-300:]

    def pos(self):
        return (self.hist[-1][1], self.hist[-1][2])


class State:
    def __init__(self):
        self.lock = threading.RLock()
        self.drv = Driver()
        self.ctrl = None
        self.player_xz = None
        self.segment = 0           # 시뮬레이터가 재시작(시각이 되돌아감)될 때마다 +1
        self.seg_t0 = None
        self.last_sim_t = None
        self.next_obs_t = None
        self.obs_idx = 0
        self.kf = EnemyKF(map_bounds=AREA if SCENARIO == "far" else MAP)
        self.pf = ParticlePredictor(bounds=AREA if SCENARIO == "far" else MAP)
        self.last_pred = None      # 직전 목격 때의 예측 (다음 목격에서 오차 확인)
        self.last_pred_pf = None
        self.errs = {"KF": [], "PF": []}   # 모델별 (10초 예측 오차, 95%반경 안 여부) 누적
        self.latest = None         # 최근 목격 + 예측 (GET /enemy_prediction)
        self.n_info = 0
        self.n_enemy = 0
        self.n_truth = 0
        self.first_info_saved = False
        self.fallen = False        # 적이 맵 밖으로 떨어졌으면 True (이후 기록 안 함)
        self.n_out = 0             # 적이 범위 밖에 있던 /get_action 횟수 (진단용)
        self.cover_t = None        # 장거리: 칸별 머문 시간 누적용 직전 시각
        self.enemy_body = None     # /info enemyBodyX (도)
        self.enemy_turret_raw = None   # /info enemyTurretX (도)
        self.enemy_xz = None       # /info enemyPos
        self.player_body = None    # /info playerBodyX (도)
        self.turret_world_mode = None  # True: enemyTurretX 가 월드 각도 / False: 차체 기준 상대 각도
        self.e_sign = None         # E 키가 시계방향이면 +1
        self.tchk = None           # 포탑 점검 (시작 시각, 시작 오차)
        self.e_flips = 0
        self.triggered = False     # 단거리: 지금 기동 중인지 (아군이 TRIGGER_DIST 안)
        self.edge_warned = False
        self.trigger_t = None
        self.plan = None           # 단거리: 기동 경로 [(x, z), ...]
        self.plan_i = 0
        self.player_route_i = 0
        self.diag = []             # (보고된 속력, 위치 변화로 구한 속력, 차체 방향, 이동 방향)


S = State()


# =============================================================================
# 적 행동
# =============================================================================
def new_ctrl(now):
    b = random.choices(list(BEHAVIORS), weights=list(BEHAVIORS.values()))[0]
    c = {"behavior": b, "t0": now, "until": now + random.uniform(*BEHAVIOR_SEC),
         "target": None, "target_t": now}
    if b == "patrol":
        wps, prev, extra = [], S.drv.pos() if S.drv.hist else None, {}
        avg = max(10.0, sum(map(sum, COVER)) / (_CNX * _CNZ))
        for _ in range(4):                       # 순찰 지점도 덜 간 칸에서, 서로 다른 칸으로
            prev, _path = pick_goal(prev, extra)
            cell = _cover_cell(prev)
            extra[cell] = extra.get(cell, 0.0) + 2 * avg
            wps.append(prev)
        c["wps"] = wps
        c["wp_i"] = 0
    if b == "stop_go":
        c["next_stop"] = now + random.uniform(10, 20)
        c["stop_until"] = 0.0
    print(f"[적 행동] {b}")
    return c


def stop_cmd():
    return {"moveWS": {"command": "STOP", "weight": 1.0},
            "moveAD": {"command": "", "weight": 0.0},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False}


def idle_cmd():
    """아무 키도 누르지 않은 상태 (STOP 아님). 우리 전차를 키보드로 조작할 때 씀."""
    return {"moveWS": {"command": "", "weight": 0.0},
            "moveAD": {"command": "", "weight": 0.0},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False}


def drive_cmd(ws="W", w=ENEMY_SPEED, ad="", ad_w=0.0):
    c = stop_cmd()
    c["moveWS"] = {"command": ws, "weight": round(w, 2)}
    if ad:
        c["moveAD"] = {"command": ad, "weight": round(min(max(ad_w, 0.1), 1.0), 2)}
    return c


def motion_heading(drv, window=1.0, min_move=0.4):
    """최근 이동 방향 (도). 거의 안 움직였으면 None."""
    h = drv.hist
    if len(h) < 2:
        return None
    t_now = h[-1][0]
    old = (h[0][1], h[0][2])
    for t, x, z in reversed(h):
        if t_now - t >= window:
            old = (x, z)
            break
    cur = drv.pos()
    if dist2d(old, cur) < min_move:
        return None
    return bearing(old, cur)


def cur_heading(drv):
    """적 차체 방향: /info enemyBodyX 가 있으면 그것 (지연 없음), 없으면 최근 이동 방향."""
    return S.enemy_body if S.enemy_body is not None else motion_heading(drv)


def turret_world():
    if S.enemy_turret_raw is None:
        return None
    if S.turret_world_mode is False and S.enemy_body is not None:
        return (S.enemy_body + S.enemy_turret_raw + TURRET_OFFSET) % 360.0
    return (S.enemy_turret_raw + TURRET_OFFSET) % 360.0


def turret_cmd(target_world):
    """포탑을 월드 방위 target_world(도) 쪽으로 돌리는 turretQE 명령."""
    cur = turret_world()
    if target_world is None or cur is None or S.e_sign is None:
        return {"command": "", "weight": 0.0}
    err = wrap180(target_world - cur)
    if abs(err) < TURRET_DEADBAND:
        S.tchk = None
        return {"command": "", "weight": 0.0}
    if TURRET_SELF_CHECK and SCENARIO == "close_aim" and abs(err) > 20:
        # 2초 동안 계속 돌렸는데 오차가 5° 이상 줄지 않았으면 E/Q 방향이 반대로 잡힌 것 → 뒤집음
        if S.tchk is None:
            S.tchk = (S.last_sim_t or 0.0, abs(err))
        elif (S.last_sim_t or 0.0) - S.tchk[0] >= 2.0:
            if abs(err) > S.tchk[1] - 5.0 and S.e_flips < 3:
                S.e_sign = -S.e_sign
                S.e_flips += 1
                print(f"[포탑 점검] 2초 동안 오차 {S.tchk[1]:.0f}° → {abs(err):.0f}° 로 줄지 않음 → E/Q 방향 뒤집음 "
                      f"(E = {'시계방향' if S.e_sign > 0 else '반시계방향'})")
            S.tchk = (S.last_sim_t or 0.0, abs(err))
    else:
        S.tchk = None
    key = "E" if (err > 0) == (S.e_sign > 0) else "Q"
    return {"command": key, "weight": round(min(max(abs(err) / TURRET_GAIN_DEG, 0.1), 1.0), 2)}


def bearing_to_player():
    if S.player_xz is None or S.enemy_xz is None:
        return None
    return bearing(S.enemy_xz, S.player_xz) % 360.0


def dist_to_player():
    if S.player_xz is None or S.enemy_xz is None:
        return None
    return dist2d(S.enemy_xz, S.player_xz)


def turn_key(drv, clockwise):
    sign = drv.d_sign or 1
    if clockwise:
        return "D" if sign > 0 else "A"
    return "A" if sign > 0 else "D"


def steer_to(target, speed=ENEMY_SPEED):
    drv = S.drv
    head = cur_heading(drv)
    if head is None:
        return drive_cmd("W", speed)
    err = wrap180(bearing(drv.pos(), target) - head)
    if abs(err) < 6:
        return drive_cmd("W", speed)
    w = speed if abs(err) < 60 else 0.3
    if abs(err) > 30 and dist2d(drv.pos(), target) < SLOW_NEAR:
        w = min(w, 0.25)                 # 목표 근처에서 크게 틀어져 있으면 천천히 돌아서 맴돌지 않게
    return drive_cmd("W", w, turn_key(drv, err > 0), abs(err) / TURN_GAIN_DEG)


def recovery(drv, now):
    """앞으로 가라고 했는데 3초 동안 1m도 못 움직이면 2초 후진+회전."""
    if now < drv.recover_until:
        return drive_cmd("S", 0.6, drv.recover_turn, 1.0)
    if now - drv.t0 < 5.0 or now < drv.recover_until + 3.0:
        return None
    if drv.fwd_since is None or now - drv.fwd_since < 3.0:   # 일부러 멈춰 있는 중이면 복구하지 않음
        return None
    old = None
    for t, x, z in reversed(drv.hist):
        if now - t >= 3.0:
            old = (x, z)
            break
    if old is not None and dist2d(old, drv.pos()) < 1.0:
        drv.recover_until = now + 2.0
        drv.recover_turn = random.choice(["A", "D"])
        drv.hist = drv.hist[-1:]
        if S.ctrl:
            S.ctrl["target"] = None   # 막힌 목표는 버림
        return drive_cmd("S", 0.6, drv.recover_turn, 1.0)
    return None


def calibrate(drv, now):
    """제자리 보정 (앞뒤로 움직이지 않음)
    1) 1.5초 D 키만 → enemyBodyX 변화 부호 = D 키 회전 방향. 같은 동안 포탑을 안 돌렸는데 enemyTurretX 가
       차체만큼 바뀌면 '월드 각도', 거의 안 바뀌면 '차체 기준 상대 각도'
    2) 1초 E 키만 → enemyTurretX 변화 부호 = E 키 회전 방향
    /info 의 차체·포탑 값이 없으면 예전 방식(직진하며 D)으로 대체"""
    c = drv.calib
    if drv.calib_t0 is None:
        drv.calib_t0 = now
        c.update(b0=S.enemy_body, r0=S.enemy_turret_raw)
    t = now - drv.calib_t0
    if c.get("fallback"):
        return _calibrate_driving(drv, now, t)
    if c.get("b0") is None:                       # /info 의 차체 방향을 기다림 (최대 5초), 없으면 예전 방식
        if S.enemy_body is not None:
            c.update(b0=S.enemy_body, r0=S.enemy_turret_raw)
            drv.calib_t0 = now
        elif t > 5.0:
            print("[보정] /info 에 enemyBodyX 가 없음 → 직진하며 보정")
            c["fallback"] = True
            drv.calib_t0 = now
        return stop_cmd()
    if t < 1.5:
        return drive_cmd("", 0.0, "D", 1.0)
    if "b1" not in c:
        c.update(b1=S.enemy_body, r1=S.enemy_turret_raw)
        db = wrap180(c["b1"] - c["b0"])
        dr = wrap180(c["r1"] - c["r0"]) if c["r0"] is not None and c["r1"] is not None else 0.0
        if abs(db) < 3:
            print(f"[보정] 제자리 회전이 거의 안 됨 (차체 변화 {db:+.1f}°) → 직진하며 보정")
            c["fallback"] = True
            drv.calib_t0 = now
            return stop_cmd()
        drv.d_sign = 1 if db > 0 else -1
        S.turret_world_mode = (abs(dr - db) < abs(dr)) if TURRET_ANGLE_MODE == "auto" else (TURRET_ANGLE_MODE == "world")
        print(f"[보정] D 키: {'시계방향' if drv.d_sign > 0 else '반시계방향'} (차체 {db:+.0f}°), "
              f"포탑 각도 규칙: {'월드 방위' if S.turret_world_mode else '차체 기준 상대각'} (포탑값 변화 {dr:+.0f}°)")
    if t < 2.0:
        return stop_cmd()
    if t < 3.0:
        c.setdefault("r2", S.enemy_turret_raw)
        cmd = stop_cmd()
        cmd["turretQE"] = {"command": "E", "weight": 1.0}
        return cmd
    dr = wrap180((S.enemy_turret_raw or 0.0) - (c.get("r2") or 0.0))
    S.e_sign = 1 if dr >= 0 else -1
    print(f"[보정] E 키: 포탑 {'시계방향' if S.e_sign > 0 else '반시계방향'} (변화 {dr:+.0f}°)")
    return None      # 보정 끝


def _calibrate_driving(drv, now, t):
    """예전 방식: 1.5초 직진 → 2초 직진+D → 이동 방향 변화 부호."""
    if t < 1.5:
        return drive_cmd("W", 0.6)
    if drv.calib_h0 is None:
        drv.calib_h0 = motion_heading(drv) or 0.0
    if t < 3.5:
        return drive_cmd("W", 0.6, "D", 1.0)
    h1 = motion_heading(drv)
    dh = wrap180(h1 - drv.calib_h0) if h1 is not None else 0.0
    drv.d_sign = 1 if dh >= 0 else -1
    S.e_sign = S.e_sign or 1
    S.turret_world_mode = (TURRET_ANGLE_MODE != "relative") if S.turret_world_mode is None else S.turret_world_mode
    print(f"[보정] D 키: {'시계방향' if drv.d_sign > 0 else '반시계방향'} (이동 방향 변화 {dh:+.0f}°). 포탑은 기본값 사용")
    return None


def enemy_policy(now):
    """시나리오별 적 명령 = 이동(moveWS, moveAD) + 포탑(turretQE)."""
    drv = S.drv
    if not drv.hist:
        return stop_cmd()
    if drv.d_sign is None or S.e_sign is None:
        cmd = calibrate(drv, now)
        if cmd is not None:
            return cmd
    if SCENARIO == "far":
        cmd = far_move(now)
        body = cur_heading(drv)
        sweep = SWEEP_DEG * math.sin(2 * math.pi * (now - drv.t0) / SWEEP_PERIOD)
        cmd["turretQE"] = turret_cmd(None if body is None else body + sweep)
    else:
        cmd = close_move(now)
        if SCENARIO == "close_aim":
            cmd["turretQE"] = turret_cmd(bearing_to_player())          # 계속 아군 조준
        else:
            cmd["turretQE"] = turret_cmd(cur_heading(drv))              # 포탑은 차체 정면 (아군 방향 아님)
    drv.fwd_since = (drv.fwd_since or now) if cmd["moveWS"]["command"] == "W" else None
    return cmd


def room_along(me, heading, limit):
    """me 에서 heading 방향으로 갈 수 있는 거리 (최대 limit).
    맵 가장자리(EDGE_MARGIN 안쪽)까지, 그리고 물(강·연못)·급경사·장애물(4m 안) 바로 앞까지."""
    r = _room_edge(me, heading, limit)
    h = math.radians(heading)
    dx, dz = math.sin(h), math.cos(h)
    step, d = 2.0, 0.0
    on_slope = terrain_bad(me[0], me[1], 3.0, CLOSE_SLOPE_HARD) == "급경사"   # 경사면에서 출발하면 평지에 닿을 때까지는 경사를 봐줌
    while d + step <= r:
        q = (me[0] + (d + step) * dx, me[1] + (d + step) * dz)
        bad = terrain_bad(q[0], q[1], 3.0, CLOSE_SLOPE_HARD)
        if on_slope and bad != "급경사":
            on_slope = False
        if on_slope and bad == "급경사":
            bad = None
        if d + step > 4.0 and (bad is not None or _clear_at(q) < 4.0):
            return max(d - 4.0, 0.0)          # 막히는 곳 4m 앞에서 멈춤
        d += step
    return r


def _room_edge(me, heading, limit):
    """me 에서 heading 방향으로 맵 가장자리(EDGE_MARGIN 안쪽)까지 갈 수 있는 거리 (최대 limit)."""
    h = math.radians(heading)
    dx, dz = math.sin(h), math.cos(h)
    r = limit
    for v, d, lo, hi in ((me[0], dx, MAP[0] + EDGE_MARGIN, MAP[1] - EDGE_MARGIN),
                         (me[1], dz, MAP[2] + EDGE_MARGIN, MAP[3] - EDGE_MARGIN)):
        if d > 1e-6:
            r = min(r, (hi - v) / d)
        elif d < -1e-6:
            r = min(r, (lo - v) / d)
    return max(r, 0.0)


def close_plan(me):
    """단거리 2 기동 경로. CLOSE_WAYPOINTS 가 있으면 그대로.
    없으면 '적→아군' 방향과 60~120° 벌어진 방향들 중 맵 안에서 가장 멀리 갈 수 있는 방향으로 PASS_DIST 이동.
    (같은 거리면 90° 에 가까운 쪽) → 이동 방향이 아군과 정면으로 마주하지 않음"""
    if CLOSE_WAYPOINTS:
        return [tuple(p) for p in CLOSE_WAYPOINTS]
    b = bearing_to_player() or 0.0
    best = None
    for off in range(60, 121, 5):
        for sgn in (1, -1):
            h = b + sgn * off
            r = room_along(me, h, PASS_DIST)
            key = (round(r), -abs(off - 90))
            if best is None or key > best[0]:
                best = (key, h, r)
    _, h, r = best
    if r < 20 and not S.edge_warned:
        S.edge_warned = True
        print(f"⚠ [경로] 맵 가장자리·물·급경사 때문에 비스듬히 갈 공간이 {r:.0f}m 뿐 → CLOSE_WAYPOINTS 를 직접 정해 주세요")
    hr = math.radians(h)
    return [(me[0] + r * math.sin(hr), me[1] + r * math.cos(hr))]


def close_move(now):
    drv = S.drv
    d = dist_to_player()
    if S.triggered and d is not None and d > TRIGGER_DIST:      # 아군이 멀어지면 정지하고 대기
        S.triggered = False
        print(f"[대기] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m > {TRIGGER_DIST:.0f}m → 정지, 다시 들어오면 기동")
    if not S.triggered:
        if d is not None and d <= TRIGGER_DIST:
            S.triggered, S.trigger_t = True, S.last_sim_t
            if SCENARIO == "close_aim" and not CLOSE_WAYPOINTS:
                S.plan = None
                print(f"[기동 시작] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m → 아군 쪽으로 접근, {AIM_STOP_DIST:.0f}m 에서 정지")
            else:
                S.plan, S.plan_i = close_plan(drv.pos()), 0
                print(f"[기동 시작] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m → 경로 {[(round(x), round(z)) for x, z in S.plan]}")
        else:
            return stop_cmd()
    rc = recovery(drv, now)
    if rc is not None:
        return rc
    if S.plan is None:                         # 단거리 1: 아군 쪽으로 접근
        if d is None or d <= AIM_STOP_DIST:
            if not S.plan_i:
                S.plan_i = 1
                print(f"[접근 끝] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m 정지 (포탑은 계속 조준)")
            return stop_cmd()
        me, b = drv.pos(), bearing(drv.pos(), S.player_xz)
        for off in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90,
                    105, -105, 120, -120, 135, -135, 150, -150, 165, -165, 180):   # 아군 쪽이 막혔으면 가장 덜 꺾인 열린 방향으로 돌아감
            if room_along(me, b + off, 12.0) >= 8.0:
                h = math.radians(b + off)
                return steer_to((me[0] + 10 * math.sin(h), me[1] + 10 * math.cos(h)), CLOSE_SPEED)
        if not S.edge_warned:                  # 사방이 막혔으면 그 자리에서 정지
            S.edge_warned = True
            print(f"[접근 멈춤] t={S.last_sim_t:.1f}s 사방이 물·절벽·장애물로 막힘 → 정지 (포탑은 계속 조준)")
        return stop_cmd()
    wp = S.plan[S.plan_i] if S.plan_i < len(S.plan) else None
    if wp is None or dist2d(drv.pos(), wp) < 6.0:
        S.plan_i += 1
        if S.plan_i >= len(S.plan):            # 경로 끝 → 아군이 아직 TRIGGER_DIST 안이므로 새 경로로 계속 이동
            S.plan, S.plan_i = close_plan(drv.pos()), 0
            print(f"[새 경로] t={S.last_sim_t:.1f}s 위치 ({drv.pos()[0]:.0f}, {drv.pos()[1]:.0f}) → "
                  f"{[(round(x), round(z)) for x, z in S.plan]}")
        wp = S.plan[S.plan_i]
    return steer_to(wp, CLOSE_SPEED)


def _set_goal(c, me, now, goal=None):
    """목표를 정하고(goal 없으면 덜 간 칸에서 뽑음) 경로를 찾아 c 에 저장."""
    path = plan_path(me, goal) if goal is not None else None
    if goal is None or path is None:
        goal, path = pick_goal(me)
    c["target"], c["path"], c["path_i"], c["target_t"] = goal, path, 0, now
    c["timeout"] = 25.0 + path_len(me, path) / 4.0      # 막혀서 못 가면 이 시간 뒤 새 목표


def _follow(c, me, now):
    """경로 따라가기: 다음 경유지가 직선으로 보이거나 가까우면 다음으로 넘어감.
    지금 위치에서 경유지까지 직선이 장애물에 걸리면(돌다가 옆으로 밀린 경우) 1초에 한 번 경로를 다시 찾음."""
    if (now - c.get("replan_t", 0.0) > 1.0 and dist2d(me, c["path"][c["path_i"]]) > WP_ARRIVE
            and not line_clear(me, c["path"][c["path_i"]], PATH_CLEAR * 0.7)):
        c["replan_t"] = now
        path = plan_path(me, c["target"])
        if path:
            c["path"], c["path_i"] = path, 0
    path = c["path"]
    while c["path_i"] < len(path) - 1 and (dist2d(me, path[c["path_i"]]) < WP_ARRIVE
                                           or line_clear(me, path[c["path_i"] + 1])):
        c["path_i"] += 1
    return _drive_to(path[c["path_i"]])


def _bad_ahead(me, heading, dist=6.0):
    """heading 방향 dist 앞이 지나갈 수 없는 지형(급경사·물)이거나 맵 끝 3m 안이면 True (장거리 구역 안)."""
    h = math.radians(heading)
    q = (me[0] + dist * math.sin(h), me[1] + dist * math.cos(h))
    if not in_area(q[0], q[1]):
        return not (MAP[0] + 3 <= q[0] <= MAP[1] - 3 and MAP[2] + 3 <= q[1] <= MAP[3] - 3)
    return _xy_cell(q) in TERR_HARD and _xy_cell(me) not in TERR_HARD


def _drive_to(target):
    """장거리용 조향: 방향이 많이 틀어져 있을수록 천천히 가면서 돌기 (크게 휘돌다 나무에 박히지 않게)."""
    drv = S.drv
    head = cur_heading(drv)
    if head is None:
        return drive_cmd("W", ENEMY_SPEED)
    me = drv.pos()
    err = wrap180(bearing(me, target) - head)
    push, near = 0.0, 99.0               # 앞쪽(±75°) AVOID_DIST 안 장애물은 반대쪽으로 비켜 감
    for o in OBSTACLES:
        d = dist2d(me, o)
        if d < AVOID_DIST:
            rel = wrap180(bearing(me, o) - head)
            if abs(rel) < 60 and d < dist2d(me, target):     # 목표보다 가까이, 앞쪽에 있는 장애물만
                p = 45.0 * (AVOID_DIST - d) / AVOID_DIST * (1 if rel < 0 else -1)
                if abs(p) > abs(push):
                    push = p
                near = min(near, d)
    if push and abs(err) < 60:
        err = wrap180(err + push)
    a = abs(err)
    if _bad_ahead(me, head) and not _bad_ahead(me, head + err):
        a = max(a, PIVOT_DEG + 1)          # 이대로 가면 6m 앞이 급경사·물 → 제자리에서 목표 쪽으로 돌기
    if a < 5:
        return drive_cmd("W", ENEMY_SPEED if near > AVOID_DIST / 2 else 0.3)
    if a > PIVOT_DEG:                    # 크게 틀어져 있으면 제자리 회전 (앞으로 가며 돌면 옆 나무에 박힘)
        return drive_cmd("", 0.0, turn_key(drv, err > 0), a / FOLLOW_TURN_GAIN_DEG)
    w = ENEMY_SPEED if a < 15 else 0.4 if a < 35 else 0.2
    return drive_cmd("W", w, turn_key(drv, err > 0), a / FOLLOW_TURN_GAIN_DEG)


def far_move(now):
    drv = S.drv
    if S.ctrl is None or now > S.ctrl["until"]:
        S.ctrl = new_ctrl(now)
    c = S.ctrl
    me = drv.pos()
    if S.cover_t is not None:
        cover_add(me, min(max(now - S.cover_t, 0.0), 1.0))
    S.cover_t = now
    rc = recovery(drv, now)
    if rc is not None:
        return rc
    if c["behavior"] == "stop_go" and now < c["stop_until"]:
        return stop_cmd()

    # 범위 밖으로 나갔거나, 경계 가까이에서 바깥으로 달리고 있으면 안쪽으로 먼저 복귀
    if not in_area(me[0], me[1]) or near_edge_outward(me[0], me[1], cur_heading(drv)):
        S.n_out += 1
        g = _side_vals(MAP_EDGE_GUARD, EDGE_GUARD)
        A = DRIVE_AREA
        nx = (me[0] < A[0] + g[0]) - (me[0] > A[1] - g[1])     # 넘은(가까운) 변의 안쪽 방향
        nz = (me[1] < A[2] + g[2]) - (me[1] > A[3] - g[3])
        if nx == 0 and nz == 0:
            nx, nz = (1 if me[0] < (A[0] + A[1]) / 2 else -1), 0
        back = (me[0] + 15.0 * nx, me[1] + 15.0 * nz)
        return _drive_to(back)          # 많이 틀어져 있으면 제자리 회전 → 바깥으로 밀려나지 않음

    if c["behavior"] == "patrol":
        if c.get("target") is None:
            _set_goal(c, me, now, c["wps"][c["wp_i"]])
        elif dist2d(me, c["target"]) < ARRIVE_DIST or now - c["target_t"] > c["timeout"]:
            c["wp_i"] = (c["wp_i"] + 1) % len(c["wps"])
            _set_goal(c, me, now, c["wps"][c["wp_i"]])
        return _follow(c, me, now)

    if c["behavior"] == "stop_go":
        if now < c["stop_until"]:
            return stop_cmd()
        if now > c["next_stop"]:
            c["stop_until"] = now + random.uniform(3, 8)
            c["next_stop"] = c["stop_until"] + random.uniform(10, 20)
            return stop_cmd()

    # wander, stop_go 이동 구간
    if c.get("target") is None or dist2d(me, c["target"]) < ARRIVE_DIST or now - c["target_t"] > c["timeout"]:
        _set_goal(c, me, now)
    return _follow(c, me, now)


# =============================================================================
# 목격 → 칼만 필터
# =============================================================================
def _check(prev, sim_t, x, z, name):
    """직전 목격 때의 예측 중 지금 시각에 해당하는 것과 실제 위치 비교 → 출력 문자열"""
    if not prev:
        return ""
    best = min(prev, key=lambda p: abs(p["t"] - sim_t))
    if abs(best["t"] - sim_t) >= 1.5:
        return ""
    e = math.hypot(best["x"] - x, best["z"] - z)
    ok = e <= best["radius95"]
    S.errs[name].append((e, ok))
    es = S.errs[name]
    mean = sum(v for v, _ in es) / len(es)
    cov = sum(1 for _, o in es if o) / len(es)
    return (f" | 직전 {best['dt']:.0f}초 예측 오차 {e:.1f}m ({'안' if ok else '밖'})"
            f" · 누적 평균 {mean:.1f}m, 95%반경 안 {cov * 100:.0f}% ({len(es)}회)")


def _write_preds(w, f, k, sim_t, preds):
    for p in preds:
        w.writerow({"segment": S.segment, "obs_idx": k, "obs_t": _f(sim_t),
                    "dt": p["dt"], "t": _f(p["t"]), "x": _f(p["x"]), "z": _f(p["z"]),
                    "cov_xx": _f(p["cov"][0][0], 4), "cov_xz": _f(p["cov"][0][1], 4),
                    "cov_zz": _f(p["cov"][1][1], 4), "radius95": _f(p["radius95"])})
    f.flush()


def observe(sim_t, x, z, heading, speed):
    S.obs_idx += 1
    k = S.obs_idx
    OBS_W.writerow({"segment": S.segment, "obs_idx": k, "t": _f(sim_t), "x": _f(x), "z": _f(z),
                    "heading": _f(heading), "speed": _f(speed)})
    OBS_F.flush()

    # 직전 예측과 비교 (직전 목격 + 10초 ≈ 지금), 칼만(KF) · 파티클(PF) 각각
    msg_kf = _check(S.last_pred, sim_t, x, z, "KF")
    msg_pf = _check(S.last_pred_pf, sim_t, x, z, "PF")

    S.kf.update(sim_t, x, z, heading, speed)
    preds = S.kf.predict(PRED_HORIZONS)
    _write_preds(PRED_W, PRED_F, k, sim_t, preds)
    S.pf.update(sim_t, x, z, heading, speed)
    preds_pf = [{kk: v for kk, v in p.items() if kk != "samples"} for p in S.pf.predict(PRED_HORIZONS)]
    _write_preds(PRED_PF_W, PRED_PF_F, k, sim_t, preds_pf)
    S.last_pred, S.last_pred_pf = preds, preds_pf
    S.latest = {"segment": S.segment, "obs_idx": k,
                "observation": {"t": sim_t, "x": x, "z": z, "heading": heading, "speed": speed},
                "velocity": S.kf.velocity(), "predictions": preds, "predictions_particle": preds_pf}
    hd = f"{heading:.0f}°" if heading is not None else "-"
    print(f"[목격 #{k}] t={sim_t:.1f}s 위치({x:.1f}, {z:.1f}) 차체방향 {hd}")
    for name, pr, msg in (("칼만  ", preds, msg_kf), ("파티클", preds_pf, msg_pf)):
        p10 = next((p for p in pr if p["dt"] == OBS_INTERVAL), pr[-1])
        print(f"    {name}: {p10['dt']:.0f}초 뒤 예측 ({p10['x']:.1f}, {p10['z']:.1f}) ±{p10['radius95']:.1f}m{msg}")


def new_segment(sim_t):
    S.segment += 1
    S.seg_t0 = sim_t
    S.next_obs_t = sim_t + OBS_INTERVAL     # 맵 시작 후 10초, 20초, ...
    S.kf.reset()
    S.pf.reset()
    S.last_pred = None
    S.last_pred_pf = None
    print(f"[구간 {S.segment}] 시뮬레이터 시각 {sim_t:.1f}s 부터 기록 시작")


# =============================================================================
# 서버: 우리 전차 (5000)
# =============================================================================
player = Flask("player")
PLAYER_HITS = {}      # 5000 포트로 들어온 요청 경로별 횟수 (진단용)


@player.before_request
def _count_player():
    p = request.path
    if p not in PLAYER_HITS:
        print(f"[우리 서버 5000] 첫 요청: {request.method} {p}")
    PLAYER_HITS[p] = PLAYER_HITS.get(p, 0) + 1


@player.route("/init", methods=["GET"])
def init():
    cfg = {"startMode": "start", "trackingMode": True, "detectMode": False, "logMode": True,
           "stereoCameraMode": False, "enemyTracking": ENEMY_TRACKING,
           "saveSnapshot": False, "saveLog": False, "saveLidarData": False,
           "saveStereoCamera": False, "lux": 30000}
    if PLAYER_START and SCENARIO == "far":
        cfg.update({"blStartX": PLAYER_START[0], "blStartY": PLAYER_START_Y, "blStartZ": PLAYER_START[1]})
    if CLOSE_PLAYER_START and SCENARIO != "far":
        cfg.update({"blStartX": CLOSE_PLAYER_START[0], "blStartY": CLOSE_PLAYER_START_Y, "blStartZ": CLOSE_PLAYER_START[1]})
    es = ENEMY_START if SCENARIO == "far" else CLOSE_ENEMY_START
    if es:
        cfg.update({"rdStartX": es[0], "rdStartY": START_Y if SCENARIO == "far" else CLOSE_START_Y, "rdStartZ": es[1]})
    print(f"[초기화] /init 요청 받음 → 시작 위치 전달: {cfg.get('rdStartX')}, {cfg.get('rdStartY')}, {cfg.get('rdStartZ')} (적)"
          + (f" / {cfg['blStartX']}, {cfg['blStartY']}, {cfg['blStartZ']} (우리)" if "blStartX" in cfg else " / 우리 전차는 기본 위치"))
    return jsonify(cfg)


@player.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


def _xyz(d, key):
    v = d.get(key)
    if isinstance(v, dict):
        return v.get("x"), v.get("y"), v.get("z")
    return None, None, None


@player.route("/info", methods=["POST"])
def info():
    d = request.get_json(force=True, silent=True) or {}
    with S.lock:
        S.n_info += 1
        if not S.first_info_saved:
            sample = {k: (v[:3] if isinstance(v, list) else v) for k, v in d.items()}
            with open(os.path.join(RUN_DIR, "first_info.json"), "w", encoding="utf-8") as f:
                json.dump(sample, f, ensure_ascii=False, indent=2)
            S.first_info_saved = True
            print(f"[확인] 첫 /info 필드: {list(d.keys())}")
            print(f"[확인] time={d.get('time')}, enemyPos={d.get('enemyPos')}, "
                  f"enemyBodyX={d.get('enemyBodyX')}, enemySpeed={d.get('enemySpeed')}")

        try:
            sim_t = float(d.get("time"))
        except (TypeError, ValueError):
            return jsonify({"status": "success", "message": "no time", "control": ""})
        if S.last_sim_t is None or sim_t < S.last_sim_t - 1.0:
            new_segment(sim_t)
        S.last_sim_t = sim_t

        ex, ey, ez = _xyz(d, "enemyPos")
        px, _, pz = _xyz(d, "playerPos")
        if px is not None:
            S.player_xz = (px, pz)
        if px is not None:
            S.player_body = d.get("playerBodyX")
        S.enemy_turret_raw = float(d["enemyTurretX"]) if d.get("enemyTurretX") is not None else None
        if ex is not None:
            S.enemy_xz = (float(ex), float(ez))
        heading = d.get("enemyBodyX")
        heading = float(heading) % 360.0 if heading is not None else None
        S.enemy_body = heading
        speed = d.get("enemySpeed")
        speed = float(speed) if speed is not None else None
        if ex is None:
            return jsonify({"status": "success", "message": "no enemy", "control": ""})
        fall_y = TERRAIN.height(float(ex), float(ez)) - FALL_DROP if TERRAIN and TERRAIN.inside(float(ex), float(ez)) else FALL_Y
        if ey is not None and float(ey) < fall_y:
            if not S.fallen:
                S.fallen = True
                TRUTH_F.flush()
                print(f"⚠ [추락] t={sim_t:.1f}s 적 높이 y={float(ey):.1f} (위치 {float(ex):.1f}, {float(ez):.1f}) → "
                      "맵 밖으로 떨어짐. 이후 기록·목격 중단. Ctrl+C 후 시뮬레이터를 다시 시작하세요")
            return jsonify({"status": "success", "message": "enemy fallen", "control": ""})

        TRUTH_W.writerow({"segment": S.segment, "sim_time": _f(sim_t), "wall_time": _f(time.time()),
                          "enemy_x": _f(ex), "enemy_y": _f(ey), "enemy_z": _f(ez),
                          "enemy_heading": _f(heading), "enemy_speed": _f(speed),
                          "player_x": _f(px), "player_z": _f(pz),
                          "behavior": (S.ctrl["behavior"] if S.ctrl else "") if SCENARIO == "far" else
                                      ("moving" if S.triggered else "waiting"),
                          "scenario": SCENARIO, "enemy_turret_raw": _f(S.enemy_turret_raw),
                          "enemy_turret_world": _f(turret_world()), "player_heading": _f(S.player_body),
                          "dist_to_player": _f(dist_to_player()), "aim_err": _f(aim_err()),
                          "move_err": _f(move_err(heading)), "triggered": int(S.triggered)})
        S.n_truth += 1
        if S.n_truth % 20 == 0:
            TRUTH_F.flush()
        diag_update(sim_t, ex, ez, heading, speed)

        if sim_t >= S.next_obs_t:
            observe(sim_t, float(ex), float(ez), heading, speed)
            S.next_obs_t += OBS_INTERVAL
            while S.next_obs_t <= sim_t:      # 수신이 끊겼다 오면 밀린 목격은 건너뜀
                S.next_obs_t += OBS_INTERVAL
    return jsonify({"status": "success", "message": "logged", "control": ""})


def aim_err():
    """적 포탑 방향과 '적→아군' 방향의 차이 (도, 0~180). 0 이면 정확히 아군을 겨눔."""
    tw, b = turret_world(), bearing_to_player()
    return None if tw is None or b is None else abs(wrap180(tw - b))


def move_err(heading):
    """적 차체(이동) 방향과 '적→아군' 방향의 차이 (도, 0~180). 0 이면 아군 쪽으로 정면 이동."""
    b = bearing_to_player()
    return None if heading is None or b is None else abs(wrap180(heading - b))


_diag_prev = {}


def diag_update(sim_t, x, z, heading, speed):
    """차체 방향·속력 단위가 예상과 맞는지 확인 (1초 간격으로 위치 변화와 비교)."""
    p = _diag_prev.get("p")
    if p is None or sim_t - p[0] >= 1.0 or sim_t < p[0]:
        if p is not None and 0 < sim_t - p[0] < 3.0:
            dt = sim_t - p[0]
            v = math.hypot(x - p[1], z - p[2]) / dt
            if v > 1.0 and heading is not None:
                S.diag.append((speed, v, heading, bearing((p[1], p[2]), (x, z))))
                S.diag = S.diag[-200:]
        _diag_prev["p"] = (sim_t, x, z)


def diag_text():
    if len(S.diag) < 5:
        return "차체방향/속력 점검: 적이 움직인 표본 부족"
    errs = sorted(abs(wrap180(h - m)) for _, _, h, m in S.diag)
    med_err = errs[len(errs) // 2]
    ratios = sorted(s / v for s, v, _, _ in S.diag if s is not None and v > 0)
    r = f"{ratios[len(ratios) // 2]:.2f}" if ratios else "-"
    ok = "정상" if med_err < 20 else "⚠ 각도 규칙이 다름 (README 참고)"
    return (f"차체방향-이동방향 차이 중앙값 {med_err:.0f}° ({ok}), "
            f"enemySpeed÷실제속력(m/s) 중앙값 {r}")


@player.route("/get_action", methods=["POST"])
def player_action():
    d = request.get_json(force=True, silent=True) or {}
    pos = d.get("position") or {}
    if pos.get("x") is not None:
        with S.lock:
            S.player_xz = (float(pos["x"]), float(pos["z"]))
    with S.lock:
        return jsonify(player_policy())


def player_policy():
    """우리 전차 시험용 자동 조종. stay: 제자리 / approach: 적 쪽으로 가다 PLAYER_STOP_DIST 에서 정지 / route: 지점 순서대로."""
    mode = PLAYER_MODE or ("stay" if SCENARIO == "far" else "approach")
    if mode == "manual":
        return idle_cmd()              # 빈 명령: STOP 을 보내면 키보드 입력을 덮어써서 안 움직임
    if mode == "stay" or S.player_xz is None or S.drv.d_sign is None:
        return stop_cmd()
    if mode == "approach":
        d = dist_to_player()
        if S.enemy_xz is None or d is None or d <= PLAYER_STOP_DIST:
            return stop_cmd()
        target = S.enemy_xz
    else:
        if S.player_route_i >= len(PLAYER_ROUTE):
            return stop_cmd()
        target = PLAYER_ROUTE[S.player_route_i]
        if dist2d(S.player_xz, target) < 6.0:
            S.player_route_i += 1
            return stop_cmd()
    if S.player_body is None:
        return drive_cmd("W", PLAYER_SPEED)
    err = wrap180(bearing(S.player_xz, target) - float(S.player_body))
    if abs(err) < 6:
        return drive_cmd("W", PLAYER_SPEED)
    w = PLAYER_SPEED if abs(err) < 60 else 0.2
    sign = S.drv.d_sign or 1           # 같은 전차 종류 → 적에서 확인한 D 키 방향을 그대로 씀
    key = ("D" if sign > 0 else "A") if err > 0 else ("A" if sign > 0 else "D")
    return drive_cmd("W", w, key, abs(err) / TURN_GAIN_DEG)


@player.route("/update_bullet", methods=["POST"])
@player.route("/update_obstacle", methods=["POST"])
@player.route("/collision", methods=["POST"])
@player.route("/set_destination", methods=["POST"])
@player.route("/stereo_image", methods=["POST"])
def ok():
    return jsonify({"status": "OK"})


@player.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@player.route("/enemy_prediction", methods=["GET"])
def enemy_prediction():
    """최근 목격과 예측 (A* 등 다른 모듈이 가져다 쓰는 용도)."""
    with S.lock:
        return jsonify(S.latest or {})


# =============================================================================
# 서버: 적 전차 (5100)
# =============================================================================
enemy = Flask("enemy")


@enemy.route("/get_action", methods=["POST"])
def enemy_action():
    d = request.get_json(force=True, silent=True) or {}
    pos = d.get("position") or {}
    now = time.time()
    with S.lock:
        S.n_enemy += 1
        if S.n_enemy <= 2:
            print(f"[적 서버 5100] 요청 {S.n_enemy}: {json.dumps(d, ensure_ascii=False)[:300]}")
        if pos.get("x") is not None and pos.get("z") is not None:
            S.drv.add(now, float(pos["x"]), float(pos["z"]))
        cmd = enemy_policy(now)
    return jsonify(cmd)


@enemy.route("/update_bullet", methods=["POST"])
@enemy.route("/collision", methods=["POST"])
def enemy_ok():
    return jsonify({"status": "OK"})


# =============================================================================
def serve(app, port):
    srv = make_server("0.0.0.0", port, app, threaded=True)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def status_line():
    b = S.ctrl["behavior"] if S.ctrl else "-"
    pos = f"({S.drv.pos()[0]:.0f}, {S.drv.pos()[1]:.0f})" if S.drv.hist else "-"
    warn = "  ⚠ 적 서버(5100)가 불리지 않음 → README '적이 안 움직일 때'" if S.n_info > 20 and S.n_enemy == 0 else ""
    if S.n_info == 0 and S.n_enemy > 20:
        warn += ("  ⚠ /info 가 안 들어옴 → 시뮬레이터 Run > Log Mode 켜기, Request Port 5000 확인"
                 f" (5000 포트 요청: {PLAYER_HITS or '없음'})")
    if SCENARIO == "far":
        out = f"범위 밖 {100 * S.n_out / max(S.n_enemy, 1):.1f}% | {cover_text()}"
    else:
        d, ae, me_ = dist_to_player(), aim_err(), move_err(S.enemy_body)
        out = (f"{'기동 중' if S.triggered else '대기'} | 아군 거리 {d:.0f}m" if d is not None else "아군 위치 없음")
        if ae is not None:
            out += f" | 포탑-아군 각 {ae:.0f}°"
        if me_ is not None:
            out += f" | 차체-아군 각 {me_:.0f}°"
        if SCENARIO == "close_noaim" and S.triggered and ae is not None and min(ae, me_ or 180) < NOAIM_MIN_DEG:
            out += f"  ⚠ 아군 쪽을 {NOAIM_MIN_DEG:.0f}° 안으로 향함"
    return (f"[상태] /info {S.n_info}회 | 적 서버 요청 {S.n_enemy}회 | 적 위치 {pos} ({b}) {out} | "
            f"목격 {S.obs_idx}회 | {diag_text()}{warn}")


if __name__ == "__main__":
    servers = [serve(player, PLAYER_PORT), serve(enemy, ENEMY_PORT)]
    print(f"우리 전차 서버 {PLAYER_PORT}, 적 서버 {ENEMY_PORT} 실행 중. 기록 폴더: {RUN_DIR}")
    print(f"시나리오: {SCENARIO}")
    if SCENARIO == "far":
        print(f"적 이동 범위 x {DRIVE_AREA[0]:.0f}~{DRIVE_AREA[1]:.0f}, z {DRIVE_AREA[2]:.0f}~{DRIVE_AREA[3]:.0f}, 포탑 좌우 ±{SWEEP_DEG:.0f}° 왕복")
        print(f"목표 후보: 25m 칸 {len(TARGETS)}개 ({sum(len(v) for v in TARGETS.values()) * PLAN_RES ** 2:.0f} m²). "
              f"제외: 경사 {SLOPE_HARD:.0f}° 초과·물·능선 위(주변보다 {RIDGE_REL}m 넘게 높은 곳)"
              if FAR_TERRAIN else "지형 높낮이 무시 (FAR_USE_TERRAIN = False) → 능선 포함 구역 전체")
    else:
        how = "아군 쪽으로 접근, 포탑은 아군 조준" if SCENARIO == "close_aim" else "아군과 비스듬히 지나감, 포탑은 차체 정면"
        print(f"아군이 {TRIGGER_DIST:.0f}m 안에 들어오면 기동 ({how}). 적 시작 위치 {CLOSE_ENEMY_START or '시뮬레이터 기본값'}")
    print(f"목격 간격 {OBS_INTERVAL:.0f}초, 예측 시점 {PRED_HORIZONS}초 뒤 (Ctrl+C 로 종료)")
    try:
        last = time.time()
        while True:
            time.sleep(1)
            if time.time() - last >= STATUS_EVERY_SEC:
                with S.lock:
                    print(status_line())
                    TRUTH_F.flush()
                last = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        with S.lock:
            for f in (TRUTH_F, OBS_F, PRED_F, PRED_PF_F):
                f.flush()
        for s in servers:
            s.shutdown()
        print(f"종료. 기록: {RUN_DIR}")
