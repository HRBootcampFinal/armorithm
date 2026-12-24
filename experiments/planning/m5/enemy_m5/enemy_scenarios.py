"""
[M5 복사본] experiments/planning/m5/enemy_m5/enemy_scenarios.py  (원본: experiments/planning/m5/enemy_far, 원본은 고치지 않음 - 사용자 결정 2026-12-22)
  바꾼 곳 (모두 'M5 복사본' 표시):
    1) 맵: data/maps/m5_far.map (집 House002, 나무 Tree004, 바위 Rock002 만)
    2) 집 House002 장애물 자리: .map 위치가 아니라 상자 가운데 (실측: 가운데가 3.3 m 치우침) / Rock002 반지름 3 m
    3) 적 시작: 영역 서쪽 (tank_autonomy/decide/planning/m5/world.ENEMY_START)
    4) 새 행동 hide_pass: 가림 벽(집 4채) 뒤 능선 길을 끝에서 끝까지, 가운데서 1초 멈춤 -> 우리 쪽에서 약 5 ~ 7초 안 보임
       무작위 행동과 따로 시간표로 끼어듦: 시작 3 ~ 10초 뒤 처음, 끝나고 30 ~ 50초마다
    5) 무작위 고정: 환경변수 TANK_ENEMY_SEED (같은 판을 다시 돌려 순수 최단경로와 비교)
    12) 견제: 우리 전차가 보이면 1초 뒤부터 포신을 우리 쪽으로, 놓치면 3초 더 겨눈 뒤 흔들기 (WATCH)
    11) 서버 켤 때 미리 계산 (warm_up), 큰 회전은 달리면서 (MOVING_TURN), 크게 꺾는 동안 포신 멈춤
    10) 시작 제자리 회전 보정 생략, 속도 0.6 -> 0.8, stop_go 정지 짧게, 목표를 우리 최단경로 쪽 칸에서 더 자주 (THREAT_BIAS)
    9) 움직임은 우리 전차 주행을 그대로 씀 (OUR_DRIVE): 공통 A* + 실측 상자 3.5 m 여유 + M4 Follower. 행동(목표 고르기)은 원본 그대로
    8) 나무도 장애물로 봄 (원본은 무시). 그래서 비켜 가기를 손봄: 진행 줄에 걸치는 장애물만, 꺾는 각은 50° 까지 (제자리 회전으로 안 이어지게)
    6) 끼임 풀기: 5초 동안 2 m 도 못 움직이면 2.5초 뒤로 (원본은 앞으로 가라 할 때만 풀어서, 벽 앞 제자리 회전으로 40초 멈춤)
    7) 목표가 거의 뒤일 때 돌던 방향 유지 (원본은 D/A 를 번갈아 눌러 떪)
  포탑 흔들기(±60°, 10초)·다른 행동·조향은 원본 그대로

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
import sys as _sys
import threading
import time
from datetime import datetime
from pathlib import Path as _Path

from flask import Flask, jsonify, request
from werkzeug.serving import make_server

_ROOT = (
    _Path(__file__).resolve().parents[4]
)  # M5 복사본: 저장소 루트 (tank_autonomy.decide.planning.m5.world 를 같이 씀)
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
from kalman_predictor import EnemyKF
from particle_predictor import ParticlePredictor

from tank_autonomy.decide.planning.m5 import world as _w5

# =============================================================================
# 설정
# =============================================================================
PLAYER_PORT = int(os.environ.get("TANK_PLAYER_PORT", "5000"))
ENEMY_PORT = int(os.environ.get("TANK_ENEMY_PORT", "5100"))

OBS_INTERVAL = 10.0  # 목격 간격 (시뮬레이터 시각, 초)
PRED_HORIZONS = [1, 2, 3, 5, 7, 10, 15, 20, 30]  # 목격 후 몇 초 뒤를 예측할지

# 적 이동 범위 (x_min, x_max, z_min, z_max). 예측 모델들도 같은 값을 씀 (area.py)
from area import AREA, AREA_POLY, MAP

DRIVE_POLY = AREA_POLY  # 장거리 적이 다니는 'ㄴ'자 구역 꼭짓점 (area.py, 2026-12-17)
DRIVE_AREA = AREA  # 그 바깥 직사각형 (x_min, x_max, z_min, z_max). 경로 격자·칸 나누기에 씀
TARGET_MARGIN = 10.0  # 목표 지점은 구역 경계(맵 끝이 아닌 변)에서 이만큼 안쪽에서 뽑음
MAP_EDGE_MARGIN = 12.0  # 구역 경계가 맵 끝(x=0, z=0)인 쪽 목표 여유
MIN_TARGET_DIST = 40.0  # 새 목표는 되도록 지금 위치에서 이만큼 이상 떨어진 칸에서 뽑음
ARRIVE_DIST = (
    12.0  # 최종 목표에 이만큼 가까워지면 도착으로 봄 (회전 반경보다 커야 목표 주위를 맴돌지 않음)
)
WP_ARRIVE = 8.0  # 경로 중간 지점은 이만큼 가까워지면 다음 지점으로
SLOW_NEAR = 25.0  # 목표가 이 거리 안인데 방향이 30° 넘게 틀어져 있으면 감속해서 회전
MAP_FILE = str(
    _ROOT / "data" / "maps" / f"{_w5.MAP_NAME}.map"
)  # M5 복사본: 새 맵 (원본 "longdist.map")
_ORIG_MAP_FILE = (
    "longdist.map"  # 장거리 맵 장애물 목록 (.map). 목표·경로를 장애물에서 떨어뜨림. 없으면 무시
)
CLOSE_MAP_FILE = "shortdist.map"  # 단거리 맵 장애물 목록 (2026-12-17 새 맵: 나무 26, 바위 43, 집 10, 벽 4 = 83개)
IGNORE_PREFIX = ()  # M5 복사본: 나무도 피함 (사용자 요청 2026-12-22). 원본은 ("Tree",) = 2026-12-17 나무 사이 빙빙 돌기 때문에 무시
OBSTACLE_RADIUS = [
    ("House", 6.0),
    ("Wall002x5", 6.0),
    ("Wall", 2.5),
    ("Rock001", 2.5),
    ("Rock002", 3.0),  # M5 복사본: Rock002 5 x 4 m
    ("Rock", 1.5),
    ("Tree", 1.0),
]  # 장애물 종류별 가정 반지름 (m). 실제보다 조금 크게 잡음
OBSTACLE_RADIUS_DEFAULT = 1.5
TANK_HALF_W = 2.0  # 우리·적 전차 차체 절반 폭 (m) 가정
AVOID_LOOK = (8.0, 18.0)  # 안전장치: 앞쪽을 볼 거리 (m). 천천히 갈 때 ~ 빠르게 갈 때
AVOID_TURN_DIST = 7.0  # 안전장치: 장애물 겉면이 이 거리 안이면 반대쪽으로 꺾음 (더 멀면 감속만)
AVOID_GO_SEC = 1.5  # 안전장치: 비켜 돈 뒤 이 시간(초) 동안 곧게 나아가 장애물을 지나침
AVOID_MARGIN = 0.5  # 안전장치: 차체 옆으로 이만큼 더 여유가 없으면 '길 위 장애물'로 봄. M5 복사본: 1.0 -> 0.5 (경로 칸은 나무 가운데에서 4 m = 통로 폭 1+2+1 과 같아서, 경로대로 가도 안전장치가 막아 제자리에서 좌우로 떪)
DEM_FILE = str(
    _ROOT / "data" / "maps" / "terrain" / "forest_river_dem.asc"
)  # 지형 높이 (ESRI ASCII). 경사·물·능선을 피하는 데 씀. 없으면 지형 고려 안 함
FAR_USE_TERRAIN = False  # 장거리: True 면 급경사·능선 위를 피함 / False(기본, 2026-12-16 요청) 면 높낮이와 상관없이 구역 전체를 고르게 돎
#   (DEM 은 시작 높이·추락 판정·단거리 물/급경사 회피에는 계속 씀)
WATER_Y = 6.0  # 높이가 이보다 낮으면 물(강·연못)로 봄 (스크린샷 강·연못 가장자리와 DEM 비교: 5.5~6)
SLOPE_HARD = 25.0  # 경사가 이보다 가파른 곳(차체 반경 안 최대값)은 지나가지 않음 (능선 옆면)
CLOSE_SLOPE_HARD = 35.0  # 단거리: 이보다 가파른 곳(강가 절벽 등)만 피함. 능선 옆면(20~31°)은 넘어감
SLOPE_SOFT = 15.0  # 경사가 이보다 가파르면 되도록 돌아감 (경로 비용)
TARGET_SLOPE = (
    14.0  # 목표 지점은 반경 3m 안 최대 경사가 이 이하인 곳 (능선 옆면에 목표를 두지 않음)
)
RIDGE_REL = 5.0  # 장거리: 주변(반경 RIDGE_R) 가장 낮은 땅보다 이만큼 넘게 높은 곳 = 능선 위 → 목표로 안 쓰고 경로도 되도록 피함
RIDGE_R = 25.0  #   (능선 꼭대기 15~17m, 양쪽 발치 8~10m). None 으로 두면 능선 위도 다님
OBSTACLE_CLEAR = 5.0  # 목표 지점은 장애물에서 이만큼 떨어진 곳
PATH_CLEAR = 4.0  # 경로(직선 구간)는 장애물에서 이만큼 이상 떨어져 지나감
PLAN_RES = 2.0  # 경로 탐색 격자 크기 (m). 나무 띠를 돌아가거나 틈으로 지나가는 경로를 찾음
PLAN_CLEAR = 6.0  # 경로 탐색 때 장애물에서 이만큼 안쪽 칸은 못 지나가는 칸으로 봄
COVER_CELL = 25.0  # 구역을 이 크기 칸으로 나눠 칸마다 머문 시간을 셈 → 덜 간 칸을 목표로 골라 구역 전체를 고르게 돎
COVER_TAU = 0.3  # 칸 고르기 무작위성: 머문 시간 차이가 (평균 × 이 값)만큼 나면 뽑힐 확률 e배 차이. 작을수록 엄격하게 고르게
MAP_EDGE_GUARD = (
    8.0  # 맵 끝(x=0, z=0) 쪽 경계는 이 거리 안에서 바깥을 향하면 제자리 회전으로 안쪽으로 돌림
)
EDGE_GUARD = 10.0  # 경계에서 이 거리 안쪽부터 바깥을 향해 달리면 미리 안쪽으로 돌림
# (z=0 은 맵 끝이라 넘어가면 맵 밖으로 떨어짐: 2026-12-15 로그 572초)
FALL_Y = (
    3.0  # 적 높이(y)가 이보다 낮으면 맵 밖으로 떨어진 것으로 보고 기록·목격 중단 (평지 y ≈ 8.6)
)
# DEM 이 있으면 대신 '그 자리 땅 높이 - FALL_DROP' 보다 낮을 때 (강바닥 높이 0.2~3 이라 고정값은 오판)
FALL_DROP = 3.0
ENEMY_START = _w5.ENEMY_START  # M5 복사본: 영역 서쪽 (원본 (80.0, 77.0))
_ORIG_ENEMY_START = (
    80.0,
    77.0,
)  # 장거리 적 시작 위치 (x, z): 주변 12m 안에 장애물 없고 반경 6m 경사 5° 미만 (예전 (45, 95)는 능선 옆면 경사 25°)
PLAYER_START = (
    280.0,
    30.0,
)  # 장거리 우리 전차 출발 (x, z): 오른쪽 아래. 강 건너 바위 언덕 (높이 9.2, 경사 12°). 구역까지 150m
PLAYER_GOAL = (10.0, 290.0)  # 장거리 우리 전차 도착 (x, z): 왼쪽 위 평지. 구역까지 150m
if (
    _w5.CASE
):  # 셀49-19 M5 복사본: 케이스마다 우리 출발·도착 (tank_autonomy/decide/planning/m5/world.py)
    PLAYER_START, PLAYER_GOAL = _w5.START, _w5.FINISH
MIN_PLAYER_GAP = 150.0  # 출발·도착 지점과 적 구역 사이 최소 거리 (시작할 때 확인해서 터미널에 표시)
PLAYER_START_Y = 14.0  # 우리 전차 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
START_Y = 12.0  # 장거리 적 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
# 땅보다 조금 높게 (낮으면 땅속에 박혀 맵 밖으로 떨어질 수 있음). 맵을 바꾸면 다시 확인
ENEMY_TRACKING = False  # True 면 시뮬레이터 내장 추격이 켜져 적 서버 대신 움직일 수 있음
# 적이 아예 안 움직이면 True 로 바꿔 보세요 (README 참고)

ENEMY_SPEED = 0.8  # 적 전진 weight (0.1~1.0). M5 복사본: 0.6 -> 0.8 (15.4 m/s, 사용자 '탐색 속도가 너무 느림' 2026-12-22)
TURN_GAIN_DEG = 90.0  # 방향 오차가 이 각도일 때 회전 weight 1.0
FOLLOW_TURN_GAIN_DEG = (
    45.0  # 장거리 경로 따라가기: 방향 오차가 이 각도면 회전 weight 1.0 (경로를 바짝 따라감)
)
AVOID_DIST = 8.0  # 장거리: 앞쪽 이 거리 안 장애물(나무·벽)은 옆으로 비켜 감
AVOID_SIDE = 2.5  # M5 복사본: 진행 줄에서 (장애물 반지름 + 이만큼) 안에 걸칠 때만 비켜 감 (차체 반폭 약 1.8 m + 여유)
PUSH_MAX = 50.0  # M5 복사본: 비켜 가기로 꺾는 각도 한도 (PIVOT_DEG 보다 작게 = 제자리 회전 안 함)
PIVOT_DEG = 60.0  # 장거리: 목표 방향과 이 각도 넘게 틀어져 있으면 제자리 회전
BEHAVIOR_SEC = (40.0, 90.0)  # 이 시간마다 적 행동을 바꿈 (초)
STOP_SEC = (1.5, 3.0)  # M5 복사본: stop_go 한 번 서는 시간 (원본 3 ~ 8초)
STOP_EVERY = (15.0, 25.0)  # M5 복사본: stop_go 서는 간격 (원본 10 ~ 20초)
THREAT_BIAS = 6.0  # M5 복사본 (셀48-6: 2 -> 6, 위험 구간 동안 적이 서쪽에만 있어 시선 21%): 목표를 우리 최단경로 쪽 칸에서 더 자주 뽑음 (0 이면 원본처럼 덜 간 칸만 봄)
AHEAD_MIN = 0.03  # M5 복사본: 바로 뒤쪽 목표의 가중치 (앞쪽 = 1)
THREAT_SCALE = 25.0  #   경로에서 이만큼 더 멀어질 때마다 가중치가 e 배 줄어듦 (m)
BEHAVIORS = {  # 행동: 뽑힐 비율
    "patrol": 1,  # 정해진 4개 지점을 순서대로 돎 (규칙적인 경로)
    "wander": 1,  # 무작위 목표 지점으로 이동, 도착하면 새 목표
    "stop_go": 1,  # wander + 가끔 3~8초 정지 (매복·관측 흉내)
}
# M5 복사본: hide_pass = 가림 벽 뒤 길(HIDE_LANE)을 끝에서 끝까지 지나감. 무작위 행동과 따로, 시간표로 끼어듦
#   (우리 주행이 1 ~ 2분이라 무작위 비율만으로는 주행 중에 한 번도 안 지날 수 있음)
HIDE_FIRST = (
    25.0,
    35.0,
)  # 시작 후 첫 hide_pass 까지 (초, 무작위). 셀48-6: 조심 주행이 위험 구간을 지나는 22 ~ 50초쯤에 맞춤 (전 3 ~ 10초)
HIDE_EVERY = (45.0, 70.0)  # hide_pass 가 끝난 뒤 다음까지 (초)
HIDE_STOP = (
    _w5.HIDE_STOP
)  # 길 가운데에서 멈추는 시간 (초, tank_autonomy/decide/planning/m5/world.py: 1초)
HIDE_LANE = _w5.HIDE_LANE  # M5 복사본: 가림 길 양 끝 (tank_autonomy/decide/planning/m5/world.py)
HIDE_ENTER = 6.0  # M5 복사본: 길 입구에 이만큼 가까워지면 길로 들어감 (m)
HIDE_APPROACH = 12.0  # M5 복사본: 입구 바깥 이만큼 떨어진 점을 먼저 거쳐 길 방향으로 들어섬 (m)
HIDE_OFF = 12.0  # M5 복사본: 길에서 이만큼 넘게 벗어나면 입구부터 다시 (m). 8 m 는 벽을 피해 비켜 가다 자꾸 처음부터 다시 (실제 실행 2026-12-22)
if _w5.CASE:  # 셀49-4 M5 복사본: 케이스 실험 (M5_CASE=c1: 팀 맵 far_map, 적 영역 = 맵 가운데 원)
    DRIVE_POLY = _w5.AREA_POLY
    DRIVE_AREA = (
        min(p[0] for p in DRIVE_POLY),
        max(p[0] for p in DRIVE_POLY),
        min(p[1] for p in DRIVE_POLY),
        max(p[1] for p in DRIVE_POLY),
    )
    THREAT_BIAS = 0.0  #   목표는 덜 간 칸만 보고 고름 = 영역을 고르게 (사용자 요청)
    HIDE_FIRST = HIDE_EVERY = (1e9, 1e9)  #   가림 길(hide_pass) 안 씀: 이 맵엔 그 벽이 없음
    TARGET_MARGIN = 15.0  #   목표를 원 가장자리에서 15 m 안쪽에서만 (셀49-6: 원 r 45 로 좁혀 20 -> 15) (10 m 면 달리면서 꺾다 원 밖으로 최대 31 m 나감: 실제 실행 2026-12-22 17:37, 밖 21%)
_SEED = os.environ.get("TANK_ENEMY_SEED")  # M5 복사본: 정수면 무작위 순서를 고정
if _SEED not in (None, ""):
    random.seed(int(_SEED))

# ---------------------------------------------------------------- 시나리오 설정
SCENARIO = "far"  # far / close_aim / close_noaim (실행 파일이나 --scenario 로 정해짐)

# 포탑
TURRET_GAIN_DEG = 30.0  # 포탑 각도 오차가 이만큼이면 회전 weight 1.0
TURRET_DEADBAND = 2.0  # 이 각도 안이면 포탑을 돌리지 않음
TURRET_OFFSET = 0.0  # enemyTurretX 에 더할 보정각(도). 로그의 '포탑-아군 각'은 0° 근처인데 화면에선 반대를 겨누면 180.0
TURRET_ANGLE_MODE = "world"  # enemyTurretX 해석: "world" = 월드 방위 (시뮬레이터 화면 Turret X 와 같음, 2026-12-15 화면으로 확인)
# "relative" = 차체 기준 / "auto" = 시작 보정에서 자동 판정 (판정이 실행마다 달라질 수 있음)
TURRET_SELF_CHECK = True  # 포탑을 돌리는데 2초 동안 오차가 줄지 않으면 E/Q 방향을 자동으로 뒤집음
SWEEP_DEG = 60.0  # 장거리: 포탑이 차체 정면 기준 좌우로 이만큼씩 왕복 (도)
SWEEP_PERIOD = 10.0  # 장거리: 좌→우→좌 한 번 왕복하는 시간 (초)

# 단거리
CLOSE_RANDOM_START = True  # 단거리: /init 마다 적·아군 시작 위치를 무작위로 뽑음 (2026-12-17). False 면 아래 고정 위치
CLOSE_RANDOM_SEED = None  # 같은 순서로 다시 뽑고 싶으면 정수 (None = 매번 다름)
CLOSE_START_DIST = (
    60.0,
    250.0,
)  # 무작위 시작: 적-아군 거리 범위 (m). 150m 안이면 바로 기동, 밖이면 아군이 다가가야 기동
CLOSE_START_EDGE = 20.0  # 무작위 시작: 맵 가장자리에서 이만큼 안쪽
CLOSE_START_SLOPE = 15.0  # 무작위 시작: 반경 4m 경사가 이 이하인 곳
CLOSE_START_CLEAR = 8.0  # 무작위 시작: 나무·바위에서 이만큼 (집·벽은 +6m) 떨어진 곳
CLOSE_SAME_SIDE = (
    True  # 무작위 시작: 적-아군 사이 직선이 강·연못을 건너지 않게 (건너면 서로 다가갈 수 없음)
)
CLOSE_ENEMY_START = (
    28.0,
    170.0,
)  # 단거리 적 시작 위치 (x, z). 2026-12-16 스크린샷 파란 표시 (능선 북쪽 끝, 땅 높이 9.6, 경사 약 20~25°)
#   shortdist.map 에서 가장 가까운 장애물 20m (나무 띠 x 36~75, z 188~214). 예전 값 (55.0, 45.0)
CLOSE_START_Y = 13.2  # 그 위치의 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
CLOSE_PLAYER_START = (
    200.0,
    100.0,
)  # 단거리 우리 전차 시작 위치 (x, z). 장애물 12m 밖, 경사 6° 미만, 높이 7.0 (예전 (215, 110)은 강가 높이 5.9 = 물)
CLOSE_PLAYER_START_Y = (
    14.0  # 우리 전차 시작 높이 (DEM 이 없을 때만 씀. 있으면 땅 높이 + 1m 로 자동)
)
TRIGGER_DIST = (
    150.0  # 아군이 이 거리(m) 안이면 적이 계속 기동, 밖이면 정지 (다시 들어오면 다시 기동)
)
CLOSE_WAYPOINTS = (
    None  # 기동 경로 [(x, z), ...] 를 직접 정하려면 입력. None 이면 아래 규칙으로 자동
)
AIM_STOP_DIST = 40.0  # 단거리 1: 아군 쪽으로 다가가다 이 거리(m)에서 정지
PASS_DIST = 60.0  # 단거리 2: 아군 방향과 비스듬히(60~120°) 이만큼 이동, 끝나면 새 경로로 계속 (아군이 TRIGGER_DIST 안일 때)
EDGE_MARGIN = 15.0  # 단거리 2: 맵 가장자리에서 이만큼 떨어진 곳까지만 이동 (맵 밖 추락 방지)
CLOSE_SPEED = 0.5  # 단거리 적 전진 weight
NOAIM_MIN_DEG = (
    45.0  # 단거리 2: 포탑·이동 방향이 아군 방향과 최소 이 각도 이상 벗어나야 함 (점검용)
)

# 우리 전차 (시험용 자동 조종)
PLAYER_MODE = "manual"  # "manual" = 키보드로 직접 조작 (서버는 명령을 보내지 않음)
# None = 시나리오 기본 (far: stay, close: approach) / "stay" / "approach" / "route"
PLAYER_ROUTE = []  # PLAYER_MODE = "route" 일 때 지나갈 지점 [(x, z), ...]
PLAYER_SPEED = 0.4  # 우리 전차 전진 weight
PLAYER_STOP_DIST = 80.0  # approach: 적과 이 거리까지 다가가면 멈춤

STATUS_EVERY_SEC = 30
LOG_ROOT = "logs"

# 실행 파일(server_*.py)이 정한 시나리오 또는 --scenario 인자
import sys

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
        raw = json.load(f).get("obstacles", [])
    n_all = len(raw)
    ALL_OBSTACLES[:] = [
        (o["position"]["x"], o["position"]["z"]) for o in raw
    ]  # 시작 위치는 나무에도 안 겹치게
    raw = [o for o in raw if not o.get("prefabName", "").startswith(IGNORE_PREFIX)]
    obs = [_box_center(o) for o in raw]  # M5 복사본: 집은 상자 가운데 (원본은 .map 위치)
    OBSTACLE_BIG[:] = [
        ("House" in o.get("prefabName", "") or "Wall" in o.get("prefabName", "")) for o in raw
    ]
    OBSTACLE_R[:] = [obstacle_radius(o.get("prefabName", "")) for o in raw]
    print(
        f"[장애물] {os.path.basename(path)} 에서 {len(obs)}개 읽음 (전체 {n_all}개 중 {', '.join(IGNORE_PREFIX)} 제외)"
    )
    return obs


def _box_center(o):
    """M5 복사본: House002 상자 가운데는 .map 위치에서 (0, -3.3) m 를 물체 돌림만큼 돌린 곳 (M5-1 실측, tank_autonomy/decide/planning/m5/prefabs.py)"""
    x, z = o["position"]["x"], o["position"]["z"]
    if not o.get("prefabName", "").startswith("House002"):
        return (x, z)
    q = o.get("rotation", {})
    a = 2 * math.atan2(q.get("y", 0.0), q.get("w", 1.0))
    cx, cz = 0.0, -3.3
    return (x + cx * math.cos(a) + cz * math.sin(a), z - cx * math.sin(a) + cz * math.cos(a))


OBSTACLE_BIG = []  # 장애물별 큰 것(집·벽)인지 (시작 위치를 더 떨어뜨림)
ALL_OBSTACLES = []  # 무시하는 종류(나무)까지 포함한 전체 장애물 위치 (시작 위치 고를 때만 씀)
OBSTACLE_R = []  # 장애물별 반지름 (m). 장애물은 .map 에 중심점만 있어서 종류별로 크기를 가정


def obstacle_radius(name):
    """장애물 종류별 가정 반지름 (m): 집·긴 벽은 크게, 나무는 줄기 기준."""
    for key, r in OBSTACLE_RADIUS:
        if name.startswith(key):
            return r
    return OBSTACLE_RADIUS_DEFAULT


OBSTACLES = load_obstacles(MAP_FILE if SCENARIO == "far" else CLOSE_MAP_FILE)
from terrain import load_terrain

TERRAIN = load_terrain(DEM_FILE, WATER_Y)
FAR_TERRAIN = (
    TERRAIN if FAR_USE_TERRAIN else None
)  # 장거리 경로·목표에 쓰는 지형 (끄면 높낮이 무시)


def ground_y(x, z, default):
    """(x, z) 땅 높이 + 1m (시작 위치 높이). DEM 이 없으면 default."""
    return round(TERRAIN.height(x, z) + 1.0, 1) if TERRAIN else default


# 시작 높이: DEM 이 있으면 그 자리 땅 높이 + 1m 로 자동 (예전 값은 나무 밑동 높이 기준 추정이라 2~5m 떠서 떨어졌음)
START_Y = ground_y(*ENEMY_START, START_Y)
PLAYER_START_Y = ground_y(*PLAYER_START, PLAYER_START_Y) if PLAYER_START else PLAYER_START_Y
CLOSE_START_Y = ground_y(*CLOSE_ENEMY_START, CLOSE_START_Y) if CLOSE_ENEMY_START else CLOSE_START_Y
CLOSE_PLAYER_START_Y = (
    ground_y(*CLOSE_PLAYER_START, CLOSE_PLAYER_START_Y)
    if CLOSE_PLAYER_START
    else CLOSE_PLAYER_START_Y
)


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


def _obs_r(k):
    return OBSTACLE_R[k] if k < len(OBSTACLE_R) else OBSTACLE_RADIUS_DEFAULT


def _clear_at(p):
    """p 에서 가장 가까운 장애물 '겉면'까지 거리 (장애물 반지름을 뺀 값)."""
    return min((dist2d(p, o) - _obs_r(k) for k, o in enumerate(OBSTACLES)), default=99.0)


def line_clear(a, b, clear=PATH_CLEAR, pen_lim=None):
    """a→b 직선이 모든 장애물에서 clear 이상 떨어져 지나가고, 지나가지 못하는 지형(물·급경사) 칸을 안 지나면 True.
    pen_lim 이 있으면 지형 비용(경사·능선)이 그보다 큰 칸도 안 지나야 True (장거리 구역 안만 검사)."""
    if not all(_seg_dist(o, a, b) - _obs_r(k) >= clear for k, o in enumerate(OBSTACLES)):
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
        if (
            c in TERR_HARD and dist2d(p, a) > 4.0
        ):  # 출발점 근처는 봐줌 (경사면에 서 있어도 빠져나오게)
            return False
        if pen_lim is not None and TERR_PEN.get(c, 0.0) > pen_lim + 1e-6 and dist2d(p, a) > 4.0:
            return False
    return True


def _poly_edges():
    """구역 변 목록 [(a, b, 안쪽 법선, 맵 끝인지)]. 꼭짓점은 반시계 방향이라 진행 방향 왼쪽이 안쪽."""
    out = []
    n = len(DRIVE_POLY)
    for k in range(n):
        a, b = DRIVE_POLY[k], DRIVE_POLY[(k + 1) % n]
        L = dist2d(a, b)
        nx, nz = -(b[1] - a[1]) / L, (b[0] - a[0]) / L
        on_map = (
            (abs(a[0] - b[0]) < 1e-6 and abs(a[0] - MAP[0]) < 1)
            or (abs(a[0] - b[0]) < 1e-6 and abs(a[0] - MAP[1]) < 1)
            or (abs(a[1] - b[1]) < 1e-6 and abs(a[1] - MAP[2]) < 1)
            or (abs(a[1] - b[1]) < 1e-6 and abs(a[1] - MAP[3]) < 1)
        )
        out.append((a, b, (nx, nz), on_map))
    return out


EDGES = _poly_edges()


def in_poly(x, z):
    """(x, z) 가 'ㄴ'자 구역 안이면 True (반직선 교차 수 홀짝)."""
    inside = False
    n = len(DRIVE_POLY)
    for k in range(n):
        (x1, z1), (x2, z2) = DRIVE_POLY[k], DRIVE_POLY[(k + 1) % n]
        if (z1 > z) != (z2 > z) and x < x1 + (z - z1) * (x2 - x1) / (z2 - z1):
            inside = not inside
    return inside


def _edge_near(x, z):
    """수직으로 내린 발이 변 위에 있는 변들만 [(거리, 안쪽 법선, 맵 끝인지)] (오목한 모서리에서 엉뚱한 변을 안 보게)."""
    out = []
    for a, b, nrm, on_map in EDGES:
        dx, dz = b[0] - a[0], b[1] - a[1]
        t = ((x - a[0]) * dx + (z - a[1]) * dz) / (dx * dx + dz * dz)
        if 0.0 <= t <= 1.0:
            out.append((abs((x - a[0]) * nrm[0] + (z - a[1]) * nrm[1]), nrm, on_map))
    return out


def _edge_dist(x, z):
    """경계까지 거리를 '경계 여유'로 나눈 값이 가장 작은 변의 (거리, 여유). 맵 끝 변은 MAP_EDGE_GUARD."""
    best = (99.0, EDGE_GUARD)
    for d, _, on_map in _edge_near(x, z):
        g = MAP_EDGE_GUARD if on_map else EDGE_GUARD
        if d / g < best[0] / best[1]:
            best = (d, g)
    for p in DRIVE_POLY:  # 볼록한 꼭짓점 근처
        d = dist2d((x, z), p)
        if d / EDGE_GUARD < best[0] / best[1]:
            best = (d, EDGE_GUARD)
    return best


def _in_margin(x, z):
    """목표 후보: 구역 안이고 각 변에서 TARGET_MARGIN(맵 끝 변은 MAP_EDGE_MARGIN) 이상 안쪽."""
    if not in_poly(x, z):
        return False
    for d, _, on_map in _edge_near(x, z):
        if d < (MAP_EDGE_MARGIN if on_map else TARGET_MARGIN):
            return False
    return all(dist2d((x, z), p) >= TARGET_MARGIN for p in DRIVE_POLY)


def _pick_box():
    m = TARGET_MARGIN
    return (DRIVE_AREA[0] + m, DRIVE_AREA[1] - m, DRIVE_AREA[2] + m, DRIVE_AREA[3] - m)


# ---------------------------------------------------------------- 경로 탐색 (A*)
# 구역을 PLAN_RES 격자로 나누고 칸마다 장애물·경계까지 거리를 미리 구해 둠.
#   - 장애물에서 PLAN_HARD 안쪽 칸: 못 지나감 (지금 위치 근처는 예외: 나무 옆에서 출발해도 빠져나올 수 있게)
#   - 장애물에서 PLAN_CLEAR 안쪽, 경계에서 EDGE_GUARD 안쪽 칸: 지나갈 수는 있지만 비용을 크게 줘서 되도록 피함
# 최단 경로를 찾은 뒤 장애물에 안 걸리는 직선 구간으로 줄여 경유지 몇 개로 만듦.
# → 나무 띠 건너편(능선 쪽·북서쪽)도 띠를 돌아가거나 틈으로 지나서 갈 수 있음.
PLAN_HARD = 3.0  # 장애물에서 이만큼 안쪽 칸은 경로로 쓰지 않음
_PNX = round((DRIVE_AREA[1] - DRIVE_AREA[0]) / PLAN_RES)
_PNZ = round((DRIVE_AREA[3] - DRIVE_AREA[2]) / PLAN_RES)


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
            if edge < 3.0 or not in_poly(x, z):
                hard.add((i, j))  # 경계 3m 안은 경로로 안 씀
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
            rel[i, j] = hh[i, j] - hh[max(i - k, 0) : i + k + 1, max(j - k, 0) : j + k + 1].min()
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
    out, cur, k = [], src, 0  # 직선으로 갈 수 있는 가장 먼 점까지 건너뛰어 경유지를 줄임
    cur_pen = TERR_PEN.get(
        s, 0.0
    )  # (A* 경로가 지난 칸보다 가파른·높은 곳을 가로지르지 않는 범위에서)
    while k < len(pts):
        far = k
        for m in range(len(pts) - 1, k, -1):
            if line_clear(cur, pts[m], pen_lim=max([cur_pen] + pens[k : m + 1])):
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
_CNX = max(1, round((DRIVE_AREA[1] - DRIVE_AREA[0]) / COVER_CELL))
_CNZ = max(1, round((DRIVE_AREA[3] - DRIVE_AREA[2]) / COVER_CELL))
COVER = [[0.0] * _CNZ for _ in range(_CNX)]  # COVER[i][j] = 칸 (i, j) 에 머문 시간 (초)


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
    seen, q = {s0}, deque([s0])  # 시작 위치에서 지나갈 수 있는 칸으로 이어진 영역
    while q:
        c = q.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (c[0] + di, c[1] + dj)
            if 0 <= n[0] < _PNX and 0 <= n[1] < _PNZ and n not in seen and n not in HARD:
                seen.add(n)
                q.append(n)
    out = {}
    for c in seen:
        x, z = _cell_xy(*c)
        if not _in_margin(x, z) or _clear_at((x, z)) < OBSTACLE_CLEAR:
            continue
        if FAR_TERRAIN is not None:
            if TERRAIN.max_slope(x, z, 3.0) > TARGET_SLOPE or terrain_bad(x, z, 3.0) is not None:
                continue
            if _on_ridge(*c):
                continue
        out.setdefault(_cover_cell((x, z)), []).append((x, z))
    return {k: v for k, v in out.items() if len(v) >= 6}  # 목표 자리가 24m² 도 안 되는 칸은 뺌


TARGETS = _target_cells()  # {덮기 칸: [목표 후보 (x, z), ...]}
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
    return (
        f"칸별 시간 최소 {min(share.values()):.0f}% / 최대 {max(share.values()):.0f}% "
        f"(다닐 수 있는 칸 {len(share)}개 중 1% 미만 {empty})"
    )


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


_ROUTE = []
_ROUTE_GAP_MIN = [0.0]


def _route_gap(pts):
    """M5 복사본: 목표 후보들에서 우리 순수 최단경로(tank_autonomy/decide/planning/m5/baseline)까지 가장 가까운 거리"""
    if not _ROUTE:
        from tank_autonomy.decide.planning.m5 import baseline as _bl

        _ROUTE.extend(map(tuple, _bl.make_route().pts[::5]))
        _ROUTE_GAP_MIN[0] = min(
            min(dist2d(q, r) for r in _ROUTE) for v in TARGETS.values() for q in v
        )
    return min(dist2d(q, r) for q in pts for r in _ROUTE)


def pick_goal(src, extra=None, head=None):
    """덜 머문 칸에서 목표를 뽑고 src 에서 가는 경로를 찾음 → (목표, 경로). extra: 앞으로 갈 예정인 칸 {(i,j): 초}.
    M5 복사본: head = 그 자리에서 보는 방향 (없으면 지금 차체 방향)"""
    vis = _norm_visits(extra)
    here = _cover_cell(src) if src else None
    head0 = (
        head
        if head is not None
        else (cur_heading(S.drv) if src and S.drv.hist and dist2d(src, S.drv.pos()) < 1.0 else None)
    )
    cand = []
    if vis:
        vmin = min(vis.values())
        tau = max(10.0, COVER_TAU * sum(vis.values()) / len(vis))
        for k, v in vis.items():
            w = math.exp(-(v - vmin) / tau)
            pts = TARGETS[k]
            if (
                head0 is not None
            ):  # M5 복사본: 지금 보는 쪽 목표를 더 자주 (뒤로 가는 목표면 제자리에서 180° 돌아야 함: 가짜 시뮬레이터에서 시간의 35% 가 제자리 회전)
                q0 = min(pts, key=lambda q: dist2d(src, q))
                w *= AHEAD_MIN + (1 - AHEAD_MIN) * max(
                    0.0, math.cos(math.radians(wrap180(bearing(src, q0) - head0)))
                )
            if THREAT_BIAS > 0:  # M5 복사본: 우리 최단경로에 가까운 칸 (적이 우리 길을 방해하게)
                w *= 1.0 + THREAT_BIAS * math.exp(
                    -(_route_gap(pts) - _ROUTE_GAP_MIN[0]) / THREAT_SCALE
                )
            if k == here:
                w *= 0.05
            elif src and min(dist2d(src, q) for q in pts) < MIN_TARGET_DIST:
                w *= (
                    0.3 if not OUR_DRIVE else 0.05
                )  # M5 복사본: 가까운 목표는 거의 안 뽑음 (20 ~ 30 m 마다 목표를 바꾸며 제자리 회전)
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
    return bool(_outward_edges(x, z, heading))


def _outward_edges(x, z, heading):
    """가까운 변 중 지금 바깥으로 향하고 있는 변들의 안쪽 법선 목록."""
    if heading is None:
        return []
    dx, dz = math.sin(math.radians(heading)), math.cos(math.radians(heading))
    out = []
    for d, nrm, on_map in _edge_near(x, z):
        if d < (MAP_EDGE_GUARD if on_map else EDGE_GUARD) and dx * nrm[0] + dz * nrm[1] < -0.2:
            out.append(nrm)
    return out


def poly_gap(p):
    """점 p 와 'ㄴ'자 구역 사이 최소 거리 (안이면 0)."""
    if in_poly(*p):
        return 0.0
    return min(_seg_dist(p, a, b) for a, b, _, _ in EDGES)


def in_area(x, z, tol=0.0):
    """장거리 구역('ㄴ'자) 안이면 True."""
    return in_poly(x, z)


def _f(v, nd=3):
    try:
        return round(float(v), nd)
    except (TypeError, ValueError):
        return None


def open_csv(name, fields):
    f = open(os.path.join(RUN_DIR, name), "w", newline="", encoding="utf-8")  # noqa: SIM115
    w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
    w.writeheader()
    return f, w


STARTS_F, STARTS_W = open_csv(
    "starts.csv", ["init", "wall_time", "enemy_x", "enemy_z", "player_x", "player_z", "dist"]
)
TRUTH_F, TRUTH_W = open_csv(
    "truth.csv",
    [
        "segment",
        "sim_time",
        "wall_time",
        "enemy_x",
        "enemy_y",
        "enemy_z",
        "enemy_heading",
        "enemy_speed",
        "player_x",
        "player_z",
        "behavior",
        "scenario",
        "enemy_turret_raw",
        "enemy_turret_world",
        "player_heading",
        "dist_to_player",
        "aim_err",
        "move_err",
        "triggered",
    ],
)
OBS_F, OBS_W = open_csv(
    "observations.csv", ["segment", "obs_idx", "t", "x", "z", "heading", "speed"]
)
PRED_F, PRED_W = open_csv(
    "predictions.csv",
    ["segment", "obs_idx", "obs_t", "dt", "t", "x", "z", "cov_xx", "cov_xz", "cov_zz", "radius95"],
)
PRED_PF_F, PRED_PF_W = open_csv(
    "predictions_particle.csv",
    [  # 파티클 필터 예측 (칼만은 predictions.csv)
        "segment",
        "obs_idx",
        "obs_t",
        "dt",
        "t",
        "x",
        "z",
        "cov_xx",
        "cov_xz",
        "cov_zz",
        "radius95",
    ],
)


# =============================================================================
# 상태
# =============================================================================
class Driver:
    """적 전차 조종 상태 (최근 위치, D 키 방향 보정, 끼임 복구)."""

    def __init__(self):
        self.hist = []  # [(wall_t, x, z)]
        self.d_sign = None  # D 키가 시계방향이면 +1
        self.calib_t0 = None
        self.calib_h0 = None
        self.recover_until = 0.0
        self.recover_turn = "D"
        self.t0 = time.time()
        self.fwd_since = None  # 전진 명령을 계속 내린 시작 시각 (끼임 복구 판단용)
        self.calib = {}  # 제자리 보정 중간값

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
        self.segment = 0  # 시뮬레이터가 재시작(시각이 되돌아감)될 때마다 +1
        self.seg_t0 = None
        self.last_sim_t = None
        self.next_obs_t = None
        self.obs_idx = 0
        self.kf = EnemyKF(map_bounds=AREA if SCENARIO == "far" else MAP)
        self.pf = ParticlePredictor(bounds=AREA if SCENARIO == "far" else MAP)
        self.last_pred = None  # 직전 목격 때의 예측 (다음 목격에서 오차 확인)
        self.last_pred_pf = None
        self.errs = {"KF": [], "PF": []}  # 모델별 (10초 예측 오차, 95%반경 안 여부) 누적
        self.latest = None  # 최근 목격 + 예측 (GET /enemy_prediction)
        self.n_info = 0
        self.n_enemy = 0
        self.n_truth = 0
        self.first_info_saved = False
        self.fallen = False  # 적이 맵 밖으로 떨어졌으면 True (이후 기록 안 함)
        self.n_out = 0  # 적이 범위 밖에 있던 /get_action 횟수 (진단용)
        self.cover_t = None  # 장거리: 칸별 머문 시간 누적용 직전 시각
        self.enemy_body = None  # /info enemyBodyX (도)
        self.enemy_turret_raw = None  # /info enemyTurretX (도)
        self.enemy_xz = None  # /info enemyPos
        self.player_body = None  # /info playerBodyX (도)
        self.turret_world_mode = (
            None  # True: enemyTurretX 가 월드 각도 / False: 차체 기준 상대 각도
        )
        self.e_sign = None  # E 키가 시계방향이면 +1
        self.tchk = None  # 포탑 점검 (시작 시각, 시작 오차)
        self.e_flips = 0
        self.triggered = False  # 단거리: 지금 기동 중인지 (아군이 TRIGGER_DIST 안)
        self.edge_warned = False
        self.trigger_t = None
        self.plan = None  # 단거리: 기동 경로 [(x, z), ...]
        self.plan_i = 0
        self.player_route_i = 0
        self.n_init = 0  # 단거리 무작위 시작 횟수
        self.n_avoid = 0  # 안전장치(장애물 회피)가 명령을 바꾼 횟수
        self.avoid_log_t = -99.0
        self.avoid_dir = None  # 회피 중 회전 방향 (True = 시계). None = 회피 중 아님
        self.avoid_go_until = 0.0
        self.diag = []  # (보고된 속력, 위치 변화로 구한 속력, 차체 방향, 이동 방향)


S = State()


# =============================================================================
# 적 행동
# =============================================================================
def new_ctrl(now, b=None):
    b = b or random.choices(list(BEHAVIORS), weights=list(BEHAVIORS.values()))[0]
    c = {
        "behavior": b,
        "t0": now,
        "until": now + random.uniform(*BEHAVIOR_SEC),
        "target": None,
        "target_t": now,
    }
    if b == "patrol":
        wps, prev, extra = [], S.drv.pos() if S.drv.hist else None, {}
        avg = max(10.0, sum(map(sum, COVER)) / (_CNX * _CNZ))
        hd = cur_heading(S.drv) if S.drv.hist else None
        for _ in range(4):  # 순찰 지점도 덜 간 칸에서, 서로 다른 칸으로
            last = prev
            prev, _path = pick_goal(prev, extra, hd)
            hd = (
                bearing(last, prev) if last is not None else None
            )  # M5 복사본: 다음 지점은 이번 구간 방향 앞쪽으로
            cell = _cover_cell(prev)
            extra[cell] = extra.get(cell, 0.0) + 2 * avg
            wps.append(prev)
        c["wps"] = wps
        c["wp_i"] = 0
    if b == "stop_go":
        c["next_stop"] = now + random.uniform(*STOP_EVERY)
        c["stop_until"] = 0.0
    if b == "hide_pass":  # M5 복사본: 가까운 끝으로 들어가서 먼 끝으로 나옴
        me = S.drv.pos() if S.drv.hist else ENEMY_START
        a, z = (
            HIDE_LANE if dist2d(me, HIDE_LANE[0]) <= dist2d(me, HIDE_LANE[1]) else HIDE_LANE[::-1]
        )
        c.update(lane=(a, z), stage=0, until=now + 120.0, stopped=False)
    print(f"[적 행동] {b}")
    return c


def stop_cmd():
    return {
        "moveWS": {"command": "STOP", "weight": 1.0},
        "moveAD": {"command": "", "weight": 0.0},
        "turretQE": {"command": "", "weight": 0.0},
        "turretRF": {"command": "", "weight": 0.0},
        "fire": False,
    }


def idle_cmd():
    """아무 키도 누르지 않은 상태 (STOP 아님). 우리 전차를 키보드로 조작할 때 씀."""
    return {
        "moveWS": {"command": "", "weight": 0.0},
        "moveAD": {"command": "", "weight": 0.0},
        "turretQE": {"command": "", "weight": 0.0},
        "turretRF": {"command": "", "weight": 0.0},
        "fire": False,
    }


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
                print(
                    f"[포탑 점검] 2초 동안 오차 {S.tchk[1]:.0f}° → {abs(err):.0f}° 로 줄지 않음 → E/Q 방향 뒤집음 "
                    f"(E = {'시계방향' if S.e_sign > 0 else '반시계방향'})"
                )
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
        w = min(w, 0.25)  # 목표 근처에서 크게 틀어져 있으면 천천히 돌아서 맴돌지 않게
    return drive_cmd("W", w, turn_key(drv, err > 0), abs(err) / TURN_GAIN_DEG)


def recovery(drv, now):
    """앞으로 가라고 했는데 3초 동안 1m도 못 움직이면 2초 후진+회전."""
    if now < drv.recover_until:
        return drive_cmd("S", 0.6, drv.recover_turn, 1.0)
    if now - drv.t0 < 5.0 or now < drv.recover_until + 3.0:
        return None
    if drv.fwd_since is None or now - drv.fwd_since < 3.0:  # 일부러 멈춰 있는 중이면 복구하지 않음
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
            S.ctrl["target"] = None  # 막힌 목표는 버림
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
    if c.get("b0") is None:  # /info 의 차체 방향을 기다림 (최대 5초), 없으면 예전 방식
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
        S.turret_world_mode = (
            (abs(dr - db) < abs(dr))
            if TURRET_ANGLE_MODE == "auto"
            else (TURRET_ANGLE_MODE == "world")
        )
        print(
            f"[보정] D 키: {'시계방향' if drv.d_sign > 0 else '반시계방향'} (차체 {db:+.0f}°), "
            f"포탑 각도 규칙: {'월드 방위' if S.turret_world_mode else '차체 기준 상대각'} (포탑값 변화 {dr:+.0f}°)"
        )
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
    return None  # 보정 끝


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
    S.turret_world_mode = (
        (TURRET_ANGLE_MODE != "relative") if S.turret_world_mode is None else S.turret_world_mode
    )
    print(
        f"[보정] D 키: {'시계방향' if drv.d_sign > 0 else '반시계방향'} (이동 방향 변화 {dh:+.0f}°). 포탑은 기본값 사용"
    )
    return None


# ---- M5 복사본: 견제 (사용자 결정 2026-12-22 '1,2,3 모두') ----
#   우리 전차 포탑이 적 쪽에서 폭 전체로 보이면 (시선만, 거리·방향 제한 없음 = 적도 사주경계) WATCH_REACT 초 뒤부터 포신을 우리 쪽으로 돌림
#   안 보이게 되면 마지막으로 본 자리를 WATCH_HOLD 초 더 겨누다가 원래 흔들기로. 적은 쏘지 않음 (사용자 결정)
#   우리 전차 쪽 계획에는 이 규칙을 쓰지 않음 (포신은 본 것으로만 판단)
WATCH = True
WATCH_REACT = 1.0
WATCH_HOLD = 3.0
_SWEEP = {"off": 0.0, "next": 0.0}  # 셀49-7: 무작위 포신 각도 (차체 기준)
_WATCH = {"since": None, "last": None, "last_t": -99.0, "on": False, "sight": None}


def _watch_us(now):
    us = getattr(S, "us_xz", None)
    if not WATCH or us is None or not S.drv.hist:
        return None
    if _WATCH["sight"] is None:
        from tank_autonomy.decide.planning.m5.sight import Sight as _Sight
        from tank_autonomy.decide.planning.m5.sight import load_objects as _lo

        _WATCH["sight"] = _Sight(_lo(_w5.MAP_NAME))
    me = S.drv.pos()
    if _WATCH["sight"].exposed(me, us):
        _WATCH["since"] = _WATCH["since"] or now
        _WATCH["last"], _WATCH["last_t"] = us, now
    else:
        _WATCH["since"] = None
    aim_on = (_WATCH["since"] is not None and now - _WATCH["since"] >= WATCH_REACT) or (
        _WATCH["on"] and now - _WATCH["last_t"] <= WATCH_HOLD
    )
    if aim_on != _WATCH["on"]:
        _WATCH["on"] = aim_on
        print(
            f"[견제] {'우리 전차 발견 -> 포신을 우리 쪽으로' if aim_on else '놓침 -> 다시 흔들기'} "
            f"(적 ({me[0]:.0f}, {me[1]:.0f}), 우리 ({_WATCH['last'][0]:.0f}, {_WATCH['last'][1]:.0f}))",
            flush=True,
        )
    return bearing(me, _WATCH["last"]) if aim_on else None


def enemy_policy(now):
    """시나리오별 적 명령 = 이동(moveWS, moveAD) + 포탑(turretQE)."""
    drv = S.drv
    if not drv.hist:
        return stop_cmd()
    if OUR_DRIVE and (
        drv.d_sign is None or S.e_sign is None
    ):  # M5 복사본: 시작할 때 제자리 회전 보정을 안 함
        drv.d_sign, S.e_sign, S.turret_world_mode = (
            1,
            1,
            True,
        )  # 실제 실행 5번 모두 'D 시계방향, E 시계방향, 포탑 월드 방위'
    if drv.d_sign is None or S.e_sign is None:
        cmd = calibrate(drv, now)
        if cmd is not None:
            return cmd
    if SCENARIO == "far":
        cmd = far_move(now)
        body = cur_heading(drv)
        if _w5.CASE:  # 셀49-7: 포신 무작위 - 차체 기준 ±SWEEP_DEG 안에서 1~3초마다 새 각도
            if now >= _SWEEP["next"]:
                _SWEEP["off"], _SWEEP["next"] = (
                    random.uniform(-SWEEP_DEG, SWEEP_DEG),
                    now + random.uniform(1.0, 3.0),
                )
            sweep = _SWEEP["off"]
        else:
            sweep = SWEEP_DEG * math.sin(2 * math.pi * (now - drv.t0) / SWEEP_PERIOD)
        aim = _watch_us(now)  # M5 복사본: 견제 - 우리 전차가 보이면 포신을 우리 쪽으로
        if aim is not None and body is not None and _w5.CASE:
            off = (
                (aim - body + 180) % 360 - 180
            )  # 셀49-7: 견제도 차체 ±SWEEP_DEG 안까지만 (사용자 가정: 포신은 바라보는 방향 ±60°)
            aim = body + max(-SWEEP_DEG, min(SWEEP_DEG, off))
        cmd["turretQE"] = turret_cmd(
            aim if aim is not None else (None if body is None else body + sweep)
        )
        if (
            OUR_DRIVE
            and cmd["moveAD"]["command"]
            and (cmd["moveWS"]["command"] != "W" or cmd["moveAD"]["weight"] > 0.5)
        ):
            cmd["turretQE"] = {
                "command": "",
                "weight": 0.0,
            }  # M5 복사본: 제자리 회전 중엔 포신을 안 흔듦 -> 차체 방향 추정이 안 흔들림 (흔들면 방향 맞추기가 8° 안으로 안 들어와 계속 돎)
    else:
        cmd = close_move(now)
        if SCENARIO == "close_aim":
            cmd["turretQE"] = turret_cmd(bearing_to_player())  # 계속 아군 조준
        else:
            cmd["turretQE"] = turret_cmd(cur_heading(drv))  # 포탑은 차체 정면 (아군 방향 아님)
    if not cmd.pop("_ours", False):  # M5 복사본: 우리 방식 명령은 안전장치를 거치지 않음
        cmd = avoid_filter(cmd, now)
    drv.fwd_since = (drv.fwd_since or now) if cmd["moveWS"]["command"] == "W" else None
    return cmd


def avoid_filter(cmd, now):
    """안전장치 (장거리·단거리 공통, 2026-12-17): 전진 명령인데 차체 앞 통로에 장애물이 있으면 무조건 비켜 감.
    통로 = 차체 정면으로 AVOID_LOOK 거리, 폭 = 장애물 반지름 + 차체 절반 폭 + AVOID_MARGIN.
    아주 가까우면(3m 안) 전진을 멈추고 제자리 회전, 그보다 멀면 감속하면서 장애물 반대쪽으로 꺾음."""
    ws = cmd["moveWS"]
    drv = S.drv
    if (
        S.avoid_dir is not None and ws["command"] != "S"
    ):  # 회피 중: 정한 방향으로 끝까지 (경로 계획과 번갈아 꺾여 제자리에 갇히지 않게)
        cmd = dict(cmd, moveWS={"command": "W", "weight": 0.3})
        ws = cmd["moveWS"]
    if ws["command"] not in ("W", "S") or not OBSTACLES:
        return cmd
    head = cur_heading(drv)
    if head is None:
        return cmd
    me = drv.pos()
    if ws["command"] == "S":  # 후진(끼임 복구): 뒤 6m 통로에 장애물이 있으면 후진 대신 제자리 회전
        bx, bz = -math.sin(math.radians(head)), -math.cos(math.radians(head))
        for k, o in enumerate(OBSTACLES):
            dx, dz = o[0] - me[0], o[1] - me[1]
            f, l = dx * bx + dz * bz, abs(dx * bz - dz * bx)
            if -_obs_r(k) < f < 6.0 + _obs_r(k) and l < _obs_r(k) + TANK_HALF_W + 0.5:
                return dict(
                    cmd,
                    moveWS={"command": "", "weight": 0.0},
                    moveAD={"command": cmd["moveAD"]["command"] or "D", "weight": 1.0},
                )
        return cmd
    h = math.radians(head)
    fx, fz = math.sin(h), math.cos(h)  # 정면
    rx, rz = math.cos(h), -math.sin(h)  # 오른쪽
    look = AVOID_LOOK[0] + (AVOID_LOOK[1] - AVOID_LOOK[0]) * min(max(ws["weight"], 0.0), 1.0)
    hit = None  # (앞 거리, 옆 거리, 반지름)
    left_free, right_free = 99.0, 99.0  # 좌우로 가장 가까운 장애물 겉면 거리 (회전 방향 고르기)
    for k, o in enumerate(OBSTACLES):
        dx, dz = o[0] - me[0], o[1] - me[1]
        f, l = dx * fx + dz * fz, dx * rx + dz * rz
        r = _obs_r(k)
        if abs(f) < look + r and abs(l) < look + r:
            side = math.hypot(f, l) - r
            if l > 0:
                right_free = min(right_free, side)
            else:
                left_free = min(left_free, side)
        if -r < f < look + r and abs(l) < r + TANK_HALF_W + AVOID_MARGIN:  # noqa: SIM102
            if hit is None or f - r < hit[0] - hit[2]:
                hit = (f, l, r)
    if hit is None:
        if (
            S.avoid_dir is not None
        ):  # 통로가 비었음 → 회피 방향 고정 해제, 잠깐(AVOID_GO_SEC) 곧게 나아가서 장애물을 지나침
            S.avoid_dir = None
            S.avoid_go_until = now + AVOID_GO_SEC
        if now < S.avoid_go_until:
            return dict(
                cmd, moveWS={"command": "W", "weight": 0.3}, moveAD={"command": "", "weight": 0.0}
            )
        return cmd
    f, l, r = hit
    if S.avoid_dir is not None:
        clockwise = S.avoid_dir  # 이미 정한 방향 유지
    elif abs(l) > 0.5:
        clockwise = l < 0  # 장애물이 왼쪽이면 오른쪽(시계)으로
    else:
        clockwise = right_free > left_free  # 정면이면 더 비어 있는 쪽으로
    S.n_avoid += 1
    if now - S.avoid_log_t > 5.0:
        S.avoid_log_t = now
        print(
            f"[회피] 앞 {max(f - r, 0):.1f}m 에 장애물 → {'오른쪽' if clockwise else '왼쪽'}으로 비켜 감 (누적 {S.n_avoid}회)"
        )
    key = turn_key(drv, clockwise)
    if (
        f - r > AVOID_TURN_DIST and S.avoid_dir is None
    ):  # 아직 멀면 속도만 줄이고 원래 조향 유지 (경로 계획이 돌아가게 둠)
        return dict(cmd, moveWS={"command": "W", "weight": round(min(ws["weight"], 0.3), 2)})
    S.avoid_dir = clockwise
    if f - r < 3.0 + TANK_HALF_W:
        return dict(
            cmd, moveWS={"command": "", "weight": 0.0}, moveAD={"command": key, "weight": 1.0}
        )  # 제자리 회전
    return dict(
        cmd,
        moveWS={"command": "W", "weight": round(min(ws["weight"], 0.3), 2)},
        moveAD={"command": key, "weight": 1.0},
    )


def room_along(me, heading, limit):
    """me 에서 heading 방향으로 갈 수 있는 거리 (최대 limit).
    맵 가장자리(EDGE_MARGIN 안쪽)까지, 그리고 물(강·연못)·급경사·장애물(4m 안) 바로 앞까지."""
    r = _room_edge(me, heading, limit)
    h = math.radians(heading)
    dx, dz = math.sin(h), math.cos(h)
    step, d = 2.0, 0.0
    on_slope = (
        terrain_bad(me[0], me[1], 3.0, CLOSE_SLOPE_HARD) == "급경사"
    )  # 경사면에서 출발하면 평지에 닿을 때까지는 경사를 봐줌
    while d + step <= r:
        q = (me[0] + (d + step) * dx, me[1] + (d + step) * dz)
        bad = terrain_bad(q[0], q[1], 3.0, CLOSE_SLOPE_HARD)
        if on_slope and bad != "급경사":
            on_slope = False
        if on_slope and bad == "급경사":
            bad = None
        if d + step > 4.0 and (bad is not None or _clear_at(q) < 4.0):
            return max(d - 4.0, 0.0)  # 막히는 곳 4m 앞에서 멈춤
        d += step
    return r


def _room_edge(me, heading, limit):
    """me 에서 heading 방향으로 맵 가장자리(EDGE_MARGIN 안쪽)까지 갈 수 있는 거리 (최대 limit)."""
    h = math.radians(heading)
    dx, dz = math.sin(h), math.cos(h)
    r = limit
    for v, d, lo, hi in (
        (me[0], dx, MAP[0] + EDGE_MARGIN, MAP[1] - EDGE_MARGIN),
        (me[1], dz, MAP[2] + EDGE_MARGIN, MAP[3] - EDGE_MARGIN),
    ):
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
        print(
            f"⚠ [경로] 맵 가장자리·물·급경사 때문에 비스듬히 갈 공간이 {r:.0f}m 뿐 → CLOSE_WAYPOINTS 를 직접 정해 주세요"
        )
    hr = math.radians(h)
    return [(me[0] + r * math.sin(hr), me[1] + r * math.cos(hr))]


def close_move(now):
    drv = S.drv
    d = dist_to_player()
    if S.triggered and d is not None and d > TRIGGER_DIST:  # 아군이 멀어지면 정지하고 대기
        S.triggered = False
        print(
            f"[대기] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m > {TRIGGER_DIST:.0f}m → 정지, 다시 들어오면 기동"
        )
    if not S.triggered:
        if d is not None and d <= TRIGGER_DIST:
            S.triggered, S.trigger_t = True, S.last_sim_t
            if SCENARIO == "close_aim" and not CLOSE_WAYPOINTS:
                S.plan = None
                print(
                    f"[기동 시작] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m → 아군 쪽으로 접근, {AIM_STOP_DIST:.0f}m 에서 정지"
                )
            else:
                S.plan, S.plan_i = close_plan(drv.pos()), 0
                print(
                    f"[기동 시작] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m → 경로 {[(round(x), round(z)) for x, z in S.plan]}"
                )
        else:
            return stop_cmd()
    rc = recovery(drv, now)
    if rc is not None:
        return rc
    if S.plan is None:  # 단거리 1: 아군 쪽으로 접근
        if d is None or d <= AIM_STOP_DIST:
            if not S.plan_i:
                S.plan_i = 1
                print(f"[접근 끝] t={S.last_sim_t:.1f}s 아군 거리 {d:.0f}m 정지 (포탑은 계속 조준)")
            return stop_cmd()
        me, b = drv.pos(), bearing(drv.pos(), S.player_xz)
        for off in (
            0,
            15,
            -15,
            30,
            -30,
            45,
            -45,
            60,
            -60,
            75,
            -75,
            90,
            -90,
            105,
            -105,
            120,
            -120,
            135,
            -135,
            150,
            -150,
            165,
            -165,
            180,
        ):  # 아군 쪽이 막혔으면 가장 덜 꺾인 열린 방향으로 돌아감
            if room_along(me, b + off, 12.0) >= 8.0:
                h = math.radians(b + off)
                return steer_to((me[0] + 10 * math.sin(h), me[1] + 10 * math.cos(h)), CLOSE_SPEED)
        if not S.edge_warned:  # 사방이 막혔으면 그 자리에서 정지
            S.edge_warned = True
            print(
                f"[접근 멈춤] t={S.last_sim_t:.1f}s 사방이 물·절벽·장애물로 막힘 → 정지 (포탑은 계속 조준)"
            )
        return stop_cmd()
    wp = S.plan[S.plan_i] if S.plan_i < len(S.plan) else None
    if wp is None or dist2d(drv.pos(), wp) < 6.0:
        S.plan_i += 1
        if S.plan_i >= len(
            S.plan
        ):  # 경로 끝 → 아군이 아직 TRIGGER_DIST 안이므로 새 경로로 계속 이동
            S.plan, S.plan_i = close_plan(drv.pos()), 0
            print(
                f"[새 경로] t={S.last_sim_t:.1f}s 위치 ({drv.pos()[0]:.0f}, {drv.pos()[1]:.0f}) → "
                f"{[(round(x), round(z)) for x, z in S.plan]}"
            )
        wp = S.plan[S.plan_i]
    return steer_to(wp, CLOSE_SPEED)


def _set_goal(c, me, now, goal=None):
    """목표를 정하고(goal 없으면 덜 간 칸에서 뽑음) 경로를 찾아 c 에 저장."""
    path = plan_path(me, goal) if goal is not None else None
    if goal is None or path is None:
        goal, path = pick_goal(me)
    c["target"], c["path"], c["path_i"], c["target_t"] = goal, path, 0, now
    c["timeout"] = 25.0 + path_len(me, path) / 4.0  # 막혀서 못 가면 이 시간 뒤 새 목표


# =============================================================================
# M5 복사본: 우리 전차 주행을 그대로 씀 (사용자 요청 2026-12-22 "우리 전차가 장애물 피하는 로직을 그대로 적용")
#   경로: 공통 A* (tank_autonomy/decide/planning/common/astar, 1 m 칸) + 장애물 상자(tank_autonomy/decide/planning/m5/prefabs 실측 크기)를 OUR_INFLATE 만큼 키움
#         + 팀원 격자의 물·급경사 칸(TERR_HARD) + 'ㄴ'자 구역 밖 칸을 막음 -> 꺾인 곳 다듬기 -> 속도 (세기 ENEMY_SPEED 까지)
#   따라가기: tank_autonomy/decide/planning/m4/drive.Follower (우리 전차와 같은 것: 미리 달려 보고 장애물에 닿을 것 같으면 멈추고 다시 맞춤)
#   원래 방식(원 모양 장애물 + 밀어내기 + 안전장치)은 OUR_DRIVE = False 로 돌아감
# =============================================================================
OUR_DRIVE = True
OUR_INFLATE = 4.0  # 적 차체 반 폭 약 2 m + 여유 2 m (3.5 m 에서 실제로 나무에 붙어 섬. 맵에서 적 구역 나무 간격을 12 m 로 넓힘)
OUR_GOAL_R = 6.0  # 목표 칸이 막혔으면 이 반경 안 빈 칸으로
MOVING_TURN = True  # 큰 회전도 달리면서 (False 면 서서 제자리 회전)
TURN_V = 5.0  # 그때 속도 (m/s): 회전 반지름 약 7 m (40°/s)
TURN_LEN = 15.0  #   이 거리 동안
NEAR_OBS_V = 7.0  # 셀49-9: 장애물(부풀린 칸)에서 NEAR_OBS_D m 안을 지나는 경로 점은 이 속도(m/s)까지 (실제 1223_093219: 15 m/s 로 집 사이를 꺾다 박힘)
NEAR_OBS_D = 3.0
HOUSE_EXTRA = 1.5  # 셀49-12: 집(7x8 m, 모서리가 각짐)은 OUR_INFLATE 보다 이만큼 더 띄움 (실제 1223_105011: 집 모서리 (132,153)·(153,184) 에서 3번 끼임)
OUR_OFF = 6.0  # 경로에서 이만큼 넘게 벗어나면 경로를 다시 찾음
_OUR = {}


def _our_init():
    import numpy as _np

    from tank_autonomy.decide.planning.common.grid_map import build_grid as _bg
    from tank_autonomy.decide.planning.common.map_loader import MapData as _MD
    from tank_autonomy.decide.planning.m5 import baseline as _bl

    B = _bl.boxes()
    g = _bg(_MD("m5_enemy", 300, _w5.ENEMY_START, _w5.ENEMY_START, B), inflate=OUR_INFLATE)
    k = int(PLAN_RES)
    for i, j in TERR_HARD:  # 물·급경사 (팀원 격자 2 m) -> 1 m 칸
        x, z = _cell_xy(i, j)
        g.blocked[
            max(0, int(x - PLAN_RES / 2)) : int(x + PLAN_RES / 2),
            max(0, int(z - PLAN_RES / 2)) : int(z + PLAN_RES / 2),
        ] = True
    for ix in range(g.n):  # 구역 밖
        for iz in range(g.n):
            if not in_poly(ix + 0.5, iz + 0.5):
                g.blocked[ix, iz] = True
    r_ = OUR_INFLATE + HOUSE_EXTRA  # 셀49-12: 집 둘레는 더 넓게 막음
    for bx in B:
        if bx.name.startswith("House"):
            x0_, x1_, z0_, z1_ = bx.x_min - r_, bx.x_max + r_, bx.z_min - r_, bx.z_max + r_
            for ix in range(max(0, int(x0_)), min(g.n, int(x1_) + 1)):
                for iz in range(max(0, int(z0_)), min(g.n, int(z1_) + 1)):
                    dx_ = max(bx.x_min - (ix + 0.5), 0.0, (ix + 0.5) - bx.x_max)
                    dz_ = max(bx.z_min - (iz + 0.5), 0.0, (iz + 0.5) - bx.z_max)
                    if dx_ * dx_ + dz_ * dz_ <= r_ * r_:
                        g.blocked[ix, iz] = True
    from scipy import ndimage as _nd

    base = g.blocked.copy()
    _OUR.update(
        grid=g,
        base=base,
        B=B,
        np=_np,
        bl=_bl,
        exit_idx=_nd.distance_transform_edt(
            base, return_distances=False, return_indices=True
        ),  # 막힌 칸마다 가장 가까운 빈 칸
        clear=_nd.distance_transform_edt(~base),
    )  # 빈 칸마다 막힌 칸까지 거리
    del k


def warm_up():
    """M5 복사본: 서버가 켜질 때 미리 계산 (실제 1222_143457: 첫 요청에서 계산하느라 처음 10초 동안 적 서버가 2번만 답함)"""
    t = time.time()
    if OUR_DRIVE and not _OUR:
        _our_init()
    if THREAT_BIAS > 0:
        _route_gap(next(iter(TARGETS.values())))
    print(f"[M5 적 복사본] 경로 지도·우리 경로 거리 미리 계산 {time.time() - t:.1f}초", flush=True)


def _our_route(c, me, goal):
    """지금 자리 -> goal 경로와 Follower 를 c 에 넣음. 못 찾으면 원래 방식으로 감"""
    c["fol"] = None
    if not OUR_DRIVE or goal is None:
        return
    if not _OUR:
        _our_init()
    from tank_autonomy.decide.planning.common.astar import astar as _astar
    from tank_autonomy.decide.planning.common.smoothing import smooth_path as _smooth
    from tank_autonomy.decide.planning.m4 import drive as _d

    g, np_ = _OUR["grid"], _OUR["np"]
    g.blocked = _OUR["base"].copy()
    ci, cj = g.to_cell(me)
    g.blocked[max(0, ci - 4) : ci + 5, max(0, cj - 4) : cj + 5] = (
        False  # 출발 자리가 막힌 칸이어도 빠져나오게
    )
    r = _astar(
        g, me, goal, goal_radius=0.0 if not g.is_blocked_cell(g.to_cell(goal)) else OUR_GOAL_R
    )
    if not r.found and _OUR["base"][min(max(ci, 0), g.n - 1), min(max(cj, 0), g.n - 1)]:
        # 셀49-9: 막힌 칸(집 틈 등)에 박혀 길이 없으면 가장 가까운 빈 칸까지 좁은 통로를 열고 다시 찾음 (실제 1223_093219: 집 3채 틈 (144,172) 에서 15초 갇힘)
        ei, ej = _OUR["exit_idx"][:, min(max(ci, 0), g.n - 1), min(max(cj, 0), g.n - 1)]
        ex = g.to_pos((int(ei), int(ej)))
        n_ = max(2, int(dist2d(me, ex) * 2))
        for k_ in range(n_ + 1):
            x_, z_ = me[0] + (ex[0] - me[0]) * k_ / n_, me[1] + (ex[1] - me[1]) * k_ / n_
            a_, b_ = g.to_cell((x_, z_))
            g.blocked[max(0, a_ - 2) : a_ + 3, max(0, b_ - 2) : b_ + 3] = False
        r = _astar(
            g, me, goal, goal_radius=0.0 if not g.is_blocked_cell(g.to_cell(goal)) else OUR_GOAL_R
        )
        print(
            f"[우리 방식] 막힌 칸 ({me[0]:.0f}, {me[1]:.0f}) 에 박힘 -> 가장 가까운 빈 칸 ({ex[0]:.0f}, {ex[1]:.0f}) 로 통로 열고 다시 찾음: "
            f"{'찾음' if r.found else '못 찾음'}",
            flush=True,
        )
    g.blocked = _OUR["base"]
    if not r.found:
        print(
            f"[우리 방식] 경로 없음 ({me[0]:.0f}, {me[1]:.0f}) -> ({goal[0]:.0f}, {goal[1]:.0f}): 원래 방식으로"
        )
        return
    end = g.to_pos(r.cells[-1])
    old, _d.CLEAR = (
        _d.CLEAR,
        OUR_INFLATE + HOUSE_EXTRA,
    )  # 셀49-12: 꺾인 곳 다듬을 때도 집 여유만큼 (다듬기가 4 m 까지 붙여서 집 모서리 2.9 m 로 지나감)
    try:
        raw = _d._resample(_smooth(g, r.cells, me, end))
        # 셀49-20: 길에서 CLEAR + 12 m 안 장애물만 넘김 (멀리 있는 상자는 다듬기 결과를 안 바꿈). 실제 1223_160733: 다듬기가 한 번에
        #   0.5~0.7초 걸려 그동안 우리 서버 응답도 밀림 -> 우리 명령 간격 1.4초 -> 우리 전차가 틀어져 집에 박힘
        lim = _d.CLEAR + 12.0
        near = [
            o
            for o in _OUR["B"]
            if np_.min(
                np_.hypot(
                    np_.maximum(np_.maximum(o.x_min - raw[:, 0], 0), raw[:, 0] - o.x_max),
                    np_.maximum(np_.maximum(o.z_min - raw[:, 1], 0), raw[:, 1] - o.z_max),
                )
            )
            < lim
        ]
        pts = _d._round(raw, near)
    finally:
        _d.CLEAR = old
    if len(pts) < 3:
        return
    sp, v = _d._speeds(pts)
    vmax = np_.full(len(pts), _d.V_MAX * ENEMY_SPEED)
    for k_, q_ in enumerate(pts):  # 셀49-9: 장애물 가까이 지나는 곳은 천천히
        a_, b_ = g.to_cell(tuple(q_))
        if 0 <= a_ < g.n and 0 <= b_ < g.n and _OUR["clear"][a_, b_] < NEAR_OBS_D:
            vmax[max(0, k_ - 6) : k_ + 3] = NEAR_OBS_V
    route = _d.Route(pts, sp, np_.minimum(v, vmax))
    head = cur_heading(S.drv)
    lead = pts[min(len(pts) - 1, 15)]
    turn = wrap180(bearing(me, lead) - head) if head is not None else 180.0
    start = (
        "drive" if abs(turn) < 60 or (MOVING_TURN and head is not None) else "align"
    )  # 이미 그쪽을 보고 있으면 바로 달림
    if (
        start == "drive" and abs(turn) >= 60
    ):  # M5 복사본: 크게 돌아야 하면 서서 제자리 회전하지 않고, 처음 TURN_LEN m 를 TURN_V 로 달리며 돎 (실제 1222_143457: 구역 끝에서 서서 180° 도는 데 8초)
        route.v[:] = np_.minimum(route.v, np_.where(sp < TURN_LEN, TURN_V, np_.inf))
    if os.environ.get("TANK_DEBUG_OURS"):
        print(
            f"[dbg-route] {time.time():.2f} {c['behavior']} from ({me[0]:.0f},{me[1]:.0f}) to ({goal[0]:.0f},{goal[1]:.0f}) start {start} turn {wrap180(bearing(me, lead) - head) if head is not None else 0:.0f}",
            flush=True,
        )
    c["fol"] = _d.Follower(
        route,
        _OUR["B"],
        finish={"x": end[0], "z": end[1], "w": 8.0, "h": 8.0},
        start=start,
        last=("W", ENEMY_SPEED, "", 0.0) if start == "drive" else None,
    )  # 도착 반경 4 m (가림 길 출구 판정 6 m 보다 작게)
    c["fol_goal"] = goal


def _our_follow(c, me, now):
    drv = S.drv
    f = c["fol"]
    off = float(_OUR["np"].min(_OUR["np"].hypot(f.r.pts[:, 0] - me[0], f.r.pts[:, 1] - me[1])))
    if off > OUR_OFF and now - c.get("replan_t", 0.0) > 1.0:
        c["replan_t"] = now
        _our_route(c, me, c["fol_goal"])
        if c.get("fol") is None:
            return stop_cmd()
        f = c["fol"]
    h = drv.hist
    old = next(
        ((t, x, z) for t, x, z in reversed(h) if h[-1][0] - t >= 0.4), None
    )  # 0.4초 넘게 전 기록과 비교 (같은 틱에 두 번 들어간 기록끼리 비교하면 늘 0)
    v = dist2d((h[-1][1], h[-1][2]), (old[1], old[2])) / (h[-1][0] - old[0]) if old else 0.0
    head = cur_heading(drv)
    if head is None:
        return drive_cmd("W", 0.3)
    ws, ww, ad, aw = f.step(me, head, v)
    if os.environ.get("TANK_DEBUG_OURS"):
        print(
            f"[dbg] {time.time():.2f} {me[0]:.1f} {me[1]:.1f} {head:.1f} {v:.1f} {f.phase} {ws} {ww:.2f} {ad or '-'} {aw:.2f}",
            flush=True,
        )
    cmd = stop_cmd()
    cmd["moveWS"] = {"command": ws, "weight": round(ww, 3)}
    cmd["moveAD"] = {"command": ad, "weight": round(aw, 3)}
    cmd["_ours"] = True  # 안전장치(avoid_filter)를 거치지 않음: 경로·Follower 가 이미 장애물을 봄
    return cmd


def _follow(c, me, now):
    """경로 따라가기: 다음 경유지가 직선으로 보이거나 가까우면 다음으로 넘어감.
    지금 위치에서 경유지까지 직선이 장애물에 걸리면(돌다가 옆으로 밀린 경우) 1초에 한 번 경로를 다시 찾음."""
    if (
        OUR_DRIVE
        and c.get("target") is not None
        and (c.get("fol") is None or c.get("fol_goal") != c["target"])
        and now - c.get("our_try_t", -9.0) > 2.0
    ):
        c["our_try_t"] = now
        _our_route(c, me, c["target"])  # M5 복사본: 목표가 바뀌면 우리 방식 경로
    if OUR_DRIVE and c.get("fol") is not None and c.get("fol_goal") == c.get("target"):
        return _our_follow(c, me, now)
    if (
        now - c.get("replan_t", 0.0) > 1.0
        and dist2d(me, c["path"][c["path_i"]]) > WP_ARRIVE
        and not line_clear(me, c["path"][c["path_i"]], PATH_CLEAR * 0.7)
    ):
        c["replan_t"] = now
        path = plan_path(me, c["target"])
        if path:
            c["path"], c["path_i"] = path, 0
    path = c["path"]
    while c["path_i"] < len(path) - 1 and (
        dist2d(me, path[c["path_i"]]) < WP_ARRIVE or line_clear(me, path[c["path_i"] + 1])
    ):
        c["path_i"] += 1
    return _drive_to(path[c["path_i"]])


def _bad_ahead(me, heading, dist=6.0):
    """heading 방향 dist 앞이 지나갈 수 없는 지형(급경사·물)이거나 맵 끝 3m 안이면 True (장거리 구역 안)."""
    h = math.radians(heading)
    q = (me[0] + dist * math.sin(h), me[1] + dist * math.cos(h))
    if not in_area(q[0], q[1]):
        return not (MAP[0] + 3 <= q[0] <= MAP[1] - 3 and MAP[2] + 3 <= q[1] <= MAP[3] - 3)
    return _xy_cell(q) in TERR_HARD and _xy_cell(me) not in TERR_HARD


def now_pivot(drv):
    """M5 복사본: 바로 앞 틱(1초 안)에도 제자리 회전 중이었나"""
    return drv.hist[-1][0] - getattr(drv, "pivot_t", -1e9) < 1.0


def _drive_to(target):
    """장거리용 조향: 방향이 많이 틀어져 있을수록 천천히 가면서 돌기 (크게 휘돌다 나무에 박히지 않게)."""
    drv = S.drv
    head = cur_heading(drv)
    if head is None:
        return drive_cmd("W", ENEMY_SPEED)
    me = drv.pos()
    err = wrap180(bearing(me, target) - head)
    push, near = 0.0, 99.0  # 앞쪽(±75°) AVOID_DIST 안 장애물은 반대쪽으로 비켜 감
    for k, o in enumerate(OBSTACLES):
        d = dist2d(me, o) - _obs_r(k) + 1.0  # 나무(반지름 1m)는 예전과 같은 거리
        if d < AVOID_DIST:
            rel = wrap180(bearing(me, o) - head)
            side = abs(
                dist2d(me, o) * math.sin(math.radians(rel))
            )  # M5 복사본: 지금 방향으로 가면 옆으로 얼마나 비켜 지나가나
            if (
                abs(rel) < 60 and d < dist2d(me, target) and side < _obs_r(k) + AVOID_SIDE
            ):  # 목표보다 가까이, 앞쪽, 진행 줄에 걸치는 장애물만
                p = 45.0 * (AVOID_DIST - d) / AVOID_DIST * (1 if rel < 0 else -1)
                if abs(p) > abs(push):
                    push = p
                near = min(near, d)
    if push and abs(err) < 60:
        err = wrap180(err + push)
        err = max(
            -PUSH_MAX, min(PUSH_MAX, err)
        )  # M5 복사본: 비켜 가기 때문에 제자리 회전까지 하지는 않음 (돌면 장애물이 옆으로 빠져 다시 돌아옴 = 나무 사이 빙빙)
    a = abs(err)
    if _bad_ahead(me, head) and not _bad_ahead(me, head + err):
        a = max(a, PIVOT_DEG + 1)  # 이대로 가면 6m 앞이 급경사·물 → 제자리에서 목표 쪽으로 돌기
    if a < 5:
        return drive_cmd("W", ENEMY_SPEED if near > AVOID_DIST / 2 else 0.3)
    if a > PIVOT_DEG:  # 크게 틀어져 있으면 제자리 회전 (앞으로 가며 돌면 옆 나무에 박힘)
        # M5 복사본: 목표가 거의 뒤(140° 넘음)면 돌던 방향을 유지 (원본은 ±180° 근처에서 D/A 를 번갈아 눌러 제자리에서 떪, 모의에서 2분 멈춤)
        cw = err > 0
        if getattr(drv, "pivot_cw", None) is not None and now_pivot(drv):
            cw = drv.pivot_cw  # 돌기 시작했으면 끝날 때까지 같은 방향 (비켜 가기·급경사 검사로 목표 쪽이 바뀌면 D/A 를 오가며 제자리에서 떪, 나무를 피하게 한 뒤 모의 32번)
        drv.pivot_cw, drv.pivot_t = cw, drv.hist[-1][0]
        return drive_cmd("", 0.0, turn_key(drv, cw), a / FOLLOW_TURN_GAIN_DEG)
    w = ENEMY_SPEED if a < 15 else 0.4 if a < 35 else 0.2
    return drive_cmd("W", w, turn_key(drv, err > 0), a / FOLLOW_TURN_GAIN_DEG)


def _hide_pass(c, me, now):
    """M5 복사본: 가림 길 지나가기. 모든 구간을 원본 경로 탐색(plan_path)과 경로 따라가기(_follow)로 감 = 장애물 회피
    0단계: 입구 바깥 HIDE_APPROACH m 점까지 (길과 같은 방향으로 들어서게)
    1단계: 입구 -> 출구. 가운데에서 HIDE_STOP 초 멈춤
    길에서 HIDE_OFF m 넘게 벗어나면 0단계부터 다시 (모의·실제에서 벽 모서리에 끼인 것 고침, 2026-12-22)"""
    a, z = c["lane"]
    L = max(dist2d(a, z), 1e-6)
    ux, uz = (z[0] - a[0]) / L, (z[1] - a[1]) / L
    if c["stage"] == 0:
        app = (a[0] - HIDE_APPROACH * ux, a[1] - HIDE_APPROACH * uz)
        if c.get("target") != app or now - c["target_t"] > c["timeout"]:
            _set_goal(c, me, now, app)
            if c["target"] != app:  # 길을 못 찾음 -> 입구로 바로
                _set_goal(c, me, now, a)
        if dist2d(me, app) < HIDE_ENTER or dist2d(me, a) < HIDE_ENTER:
            path = plan_path(me, z) or [a, z]
            c.update(
                stage=1,
                target=z,
                path=path,
                path_i=0,
                target_t=now,
                timeout=30.0 + HIDE_STOP,
                t_in=now,
            )
            print(f"[가림 길] 들어감 ({me[0]:.0f}, {me[1]:.0f}) -> 출구 ({z[0]:.0f}, {z[1]:.0f})")
        return _follow(c, me, now)
    t = (me[0] - a[0]) * ux + (me[1] - a[1]) * uz
    off = abs((me[0] - a[0]) * uz - (me[1] - a[1]) * ux)
    if off > HIDE_OFF or t < -(
        HIDE_APPROACH + HIDE_ENTER
    ):  # 입구 바깥 점(-HIDE_APPROACH)에서 들어서므로 그 뒤만 벗어남으로 봄
        print(
            f"[가림 길] 길에서 벗어남 (옆으로 {off:.0f} m, 위치 ({me[0]:.0f}, {me[1]:.0f})) -> 입구부터 다시"
        )
        c.update(stage=0, target=None)
        return stop_cmd()  # 다음 틱 0단계에서 입구 바깥 점으로 새 경로 (여기서 _follow 를 부르면 목표 없이 경로를 찾다 멈춤)
    mid = ((a[0] + z[0]) / 2, (a[1] + z[1]) / 2)
    if HIDE_STOP > 0 and not c["stopped"] and dist2d(me, mid) < 4.0:
        c.update(stopped=True, stop_until=now + HIDE_STOP)
        print(f"[가림 길] 가운데에서 {HIDE_STOP:.0f}초 멈춤")
    if now < c.get("stop_until", 0.0):
        return stop_cmd()
    if dist2d(me, z) < HIDE_ENTER or now - c["target_t"] > c["timeout"]:
        print(f"[가림 길] 나옴 ({me[0]:.0f}, {me[1]:.0f}) {now - c.get('t_in', now):.1f}초")
        c["until"] = now  # 다음 틱에 새 행동
    return _follow(c, me, now)


STUCK_SEC_ALIGN = 10.0  # M5 복사본: 우리 방식으로 서서 방향을 맞추는 중일 때
STUCK_SEC, STUCK_M = (
    5.0,
    2.0,
)  # M5 복사본: 이 시간 동안 이만큼도 못 움직이면 끼인 것 (8초 -> 5초: 실제 실행에서 나무 사이에 6초 넘게 서 있음)


def _stuck(c, drv, now):
    """M5 복사본: 일부러 서 있는 중(stop_go 정지, 가림 길 멈춤)이 아닌데 STUCK_SEC 초 동안 STUCK_M m 도 못 움직였나"""
    if (
        now < c.get("stop_until", 0.0) + STUCK_SEC
        or now - drv.t0 < 10.0
        or now < drv.recover_until + 3.0
    ):  # 일부러 선 시간은 빼고 셈
        return False
    f = c.get("fol")
    sec = (
        STUCK_SEC_ALIGN if f is not None and f.phase == "align" else STUCK_SEC
    )  # 제자리에서 방향 맞추는 중(180° 면 4~5초)은 더 기다림
    if not drv.hist or now - drv.hist[0][0] < sec:
        return False
    me = drv.pos()  # 지난 STUCK_SEC 초 동안 지금 자리에서 STUCK_M m 밖으로 나간 적이 없어야 끼임 (한 바퀴 돌아 제자리로 온 것은 아님)
    return all(dist2d((x, z), me) < STUCK_M for t, x, z in drv.hist if now - t <= sec)


def far_move(now):
    drv = S.drv
    if getattr(S, "next_hide", None) is None:  # M5 복사본: hide_pass 시간표
        S.next_hide = now + random.uniform(*HIDE_FIRST)
    if S.ctrl is not None and S.ctrl["behavior"] == "hide_pass" and now > S.ctrl["until"]:
        S.next_hide = now + random.uniform(*HIDE_EVERY)
    if now >= S.next_hide and (S.ctrl is None or S.ctrl["behavior"] != "hide_pass"):
        S.ctrl, S.next_hide = new_ctrl(now, "hide_pass"), float("inf")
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
    if _stuck(
        c, drv, now
    ):  # M5 복사본: 제자리 회전만 하며 못 빠져나올 때도 뒤로 빠짐 (원본 recovery 는 '앞으로 가라' 할 때만)
        drv.recover_until = now + 2.5
        drv.recover_turn = random.choice(["A", "D"])
        drv.hist = drv.hist[-1:]
        c["target"] = None
        if c["behavior"] == "hide_pass":
            c["stage"] = 0
        f = c.get("fol")
        info = (
            f" / 우리 방식 단계 {f.phase}, 마지막 명령 {f.last}, 목표 {c.get('target')}"
            if f is not None
            else ""
        )
        print(
            f"[끼임] {STUCK_SEC:.0f}초 동안 {STUCK_M:.0f} m 도 못 움직임 ({me[0]:.0f}, {me[1]:.0f}) ({c['behavior']}){info} -> 2.5초 뒤로 빠지고 목표 다시"
        )
        return drive_cmd("S", 0.6, drv.recover_turn, 1.0)
    if c["behavior"] == "stop_go" and now < c["stop_until"]:
        return stop_cmd()

    # 범위 밖으로 나갔거나, 경계 가까이에서 바깥으로 달리고 있으면 안쪽으로 먼저 복귀
    if not in_area(me[0], me[1]) or near_edge_outward(me[0], me[1], cur_heading(drv)):
        S.n_out += (
            0 if in_area(me[0], me[1]) else 1
        )  # 셀49-7: '범위 밖' 은 진짜 밖일 때만 셈 (경계 앞 돌림은 안 셈)
        ns = _outward_edges(me[0], me[1], cur_heading(drv))
        if not in_poly(me[0], me[1]) or not ns:  # 구역 밖: 가장 가까운 목표 후보 쪽으로
            allp = [q for v in TARGETS.values() for q in v] or [
                ((DRIVE_AREA[0] + DRIVE_AREA[1]) / 2, (DRIVE_AREA[2] + DRIVE_AREA[3]) / 2)
            ]
            q = min(allp, key=lambda q: dist2d(me, q))
            L = max(dist2d(me, q), 1e-6)
            ns = [((q[0] - me[0]) / L, (q[1] - me[1]) / L)]
        nx, nz = sum(n[0] for n in ns), sum(n[1] for n in ns)  # 넘은(가까운) 변의 안쪽 방향
        back = (me[0] + 15.0 * nx, me[1] + 15.0 * nz)
        return _drive_to(back)  # 많이 틀어져 있으면 제자리 회전 → 바깥으로 밀려나지 않음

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
            c["stop_until"] = now + random.uniform(*STOP_SEC)
            c["next_stop"] = c["stop_until"] + random.uniform(*STOP_EVERY)
            return stop_cmd()

    if c["behavior"] == "hide_pass":  # M5 복사본
        return _hide_pass(c, me, now)

    # wander, stop_go 이동 구간
    if (
        c.get("target") is None
        or dist2d(me, c["target"]) < ARRIVE_DIST
        or now - c["target_t"] > c["timeout"]
    ):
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
    return (
        f" | 직전 {best['dt']:.0f}초 예측 오차 {e:.1f}m ({'안' if ok else '밖'})"
        f" · 누적 평균 {mean:.1f}m, 95%반경 안 {cov * 100:.0f}% ({len(es)}회)"
    )


def _write_preds(w, f, k, sim_t, preds):
    for p in preds:
        w.writerow(
            {
                "segment": S.segment,
                "obs_idx": k,
                "obs_t": _f(sim_t),
                "dt": p["dt"],
                "t": _f(p["t"]),
                "x": _f(p["x"]),
                "z": _f(p["z"]),
                "cov_xx": _f(p["cov"][0][0], 4),
                "cov_xz": _f(p["cov"][0][1], 4),
                "cov_zz": _f(p["cov"][1][1], 4),
                "radius95": _f(p["radius95"]),
            }
        )
    f.flush()


def observe(sim_t, x, z, heading, speed):
    S.obs_idx += 1
    k = S.obs_idx
    OBS_W.writerow(
        {
            "segment": S.segment,
            "obs_idx": k,
            "t": _f(sim_t),
            "x": _f(x),
            "z": _f(z),
            "heading": _f(heading),
            "speed": _f(speed),
        }
    )
    OBS_F.flush()

    # 직전 예측과 비교 (직전 목격 + 10초 ≈ 지금), 칼만(KF) · 파티클(PF) 각각
    msg_kf = _check(S.last_pred, sim_t, x, z, "KF")
    msg_pf = _check(S.last_pred_pf, sim_t, x, z, "PF")

    S.kf.update(sim_t, x, z, heading, speed)
    preds = S.kf.predict(PRED_HORIZONS)
    _write_preds(PRED_W, PRED_F, k, sim_t, preds)
    S.pf.update(sim_t, x, z, heading, speed)
    preds_pf = [
        {kk: v for kk, v in p.items() if kk != "samples"} for p in S.pf.predict(PRED_HORIZONS)
    ]
    _write_preds(PRED_PF_W, PRED_PF_F, k, sim_t, preds_pf)
    S.last_pred, S.last_pred_pf = preds, preds_pf
    S.latest = {
        "segment": S.segment,
        "obs_idx": k,
        "observation": {"t": sim_t, "x": x, "z": z, "heading": heading, "speed": speed},
        "velocity": S.kf.velocity(),
        "predictions": preds,
        "predictions_particle": preds_pf,
    }
    hd = f"{heading:.0f}°" if heading is not None else "-"
    print(f"[목격 #{k}] t={sim_t:.1f}s 위치({x:.1f}, {z:.1f}) 차체방향 {hd}")
    for name, pr, msg in (("칼만  ", preds, msg_kf), ("파티클", preds_pf, msg_pf)):
        p10 = next((p for p in pr if p["dt"] == OBS_INTERVAL), pr[-1])
        print(
            f"    {name}: {p10['dt']:.0f}초 뒤 예측 ({p10['x']:.1f}, {p10['z']:.1f}) ±{p10['radius95']:.1f}m{msg}"
        )


_START_RNG = random.Random(CLOSE_RANDOM_SEED)


def start_ok(p, edge=None):
    """무작위 시작 자리로 괜찮은지: 맵 가장자리 안쪽, 물·급경사 아님, 장애물에서 떨어짐."""
    e = CLOSE_START_EDGE if edge is None else edge
    if not (MAP[0] + e <= p[0] <= MAP[1] - e and MAP[2] + e <= p[1] <= MAP[3] - e):
        return False
    if TERRAIN is not None and (
        TERRAIN.is_water(p[0], p[1], 6.0) or TERRAIN.max_slope(p[0], p[1], 4.0) > CLOSE_START_SLOPE
    ):
        return False
    for k, o in enumerate(OBSTACLES):
        big = OBSTACLE_BIG[k] if k < len(OBSTACLE_BIG) else False
        if dist2d(p, o) < CLOSE_START_CLEAR + (6.0 if big else 0.0):
            return False
    return all(dist2d(p, o) >= CLOSE_START_CLEAR for o in ALL_OBSTACLES)


def _crosses_water(a, b):
    if TERRAIN is None:
        return False
    n = max(1, int(dist2d(a, b) / 2.0))
    return any(
        TERRAIN.is_water(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
        for k in range(n + 1)
    )


def random_close_starts():
    """단거리 무작위 시작: (적 위치, 아군 위치). 거리는 CLOSE_START_DIST 안에서 고르게."""
    rng = _START_RNG
    for _ in range(20):
        d = rng.uniform(*CLOSE_START_DIST)  # 거리를 먼저 뽑아서 거리 분포가 고르게
        for _ in range(500):
            e = (rng.uniform(MAP[0], MAP[1]), rng.uniform(MAP[2], MAP[3]))
            if not start_ok(e):
                continue
            h = rng.uniform(0.0, 2.0 * math.pi)
            p = (e[0] + d * math.sin(h), e[1] + d * math.cos(h))
            if start_ok(p) and not (CLOSE_SAME_SIDE and _crosses_water(e, p)):
                return e, p
    print("⚠ [무작위 시작] 조건에 맞는 자리를 못 찾음 → 고정 위치 사용")
    return CLOSE_ENEMY_START, CLOSE_PLAYER_START


def reset_close_state():
    """새 판(/init)마다 단거리 기동 상태를 처음으로."""
    S.triggered = False
    S.trigger_t = None
    S.plan, S.plan_i = None, 0
    S.edge_warned = False
    S.avoid_dir, S.avoid_go_until = None, 0.0
    S.drv.recover_until = 0.0
    S.drv.fwd_since = None
    S.drv.hist = []


def new_segment(sim_t):
    S.segment += 1
    S.seg_t0 = sim_t
    S.next_obs_t = sim_t + OBS_INTERVAL  # 맵 시작 후 10초, 20초, ...
    S.kf.reset()
    S.pf.reset()
    S.last_pred = None
    S.last_pred_pf = None
    print(f"[구간 {S.segment}] 시뮬레이터 시각 {sim_t:.1f}s 부터 기록 시작")


# =============================================================================
# 서버: 우리 전차 (5000)
# =============================================================================
player = Flask("player")
PLAYER_HITS = {}  # 5000 포트로 들어온 요청 경로별 횟수 (진단용)


@player.before_request
def _count_player():
    p = request.path
    if p not in PLAYER_HITS:
        print(f"[우리 서버 5000] 첫 요청: {request.method} {p}")
    PLAYER_HITS[p] = PLAYER_HITS.get(p, 0) + 1


@player.route("/init", methods=["GET"])
def init():
    cfg = {
        "startMode": "start",
        "trackingMode": True,
        "detectMode": False,
        "logMode": True,
        "stereoCameraMode": False,
        "enemyTracking": ENEMY_TRACKING,
        "saveSnapshot": False,
        "saveLog": False,
        "saveLidarData": False,
        "saveStereoCamera": False,
        "lux": 30000,
    }
    if PLAYER_START and SCENARIO == "far":
        cfg.update(
            {"blStartX": PLAYER_START[0], "blStartY": PLAYER_START_Y, "blStartZ": PLAYER_START[1]}
        )
    if SCENARIO != "far" and CLOSE_RANDOM_START:
        e, p = random_close_starts()
        reset_close_state()
        S.n_init += 1
        d = dist2d(e, p)
        cfg.update(
            {
                "rdStartX": round(e[0], 2),
                "rdStartY": ground_y(*e, CLOSE_START_Y),
                "rdStartZ": round(e[1], 2),
                "blStartX": round(p[0], 2),
                "blStartY": ground_y(*p, CLOSE_PLAYER_START_Y),
                "blStartZ": round(p[1], 2),
            }
        )
        STARTS_W.writerow(
            {
                "init": S.n_init,
                "wall_time": _f(time.time()),
                "enemy_x": _f(e[0]),
                "enemy_z": _f(e[1]),
                "player_x": _f(p[0]),
                "player_z": _f(p[1]),
                "dist": _f(d),
            }
        )
        STARTS_F.flush()
        print(
            f"[무작위 시작 #{S.n_init}] 적 ({e[0]:.0f}, {e[1]:.0f}) / 아군 ({p[0]:.0f}, {p[1]:.0f}) 거리 {d:.0f}m "
            f"→ {'바로 기동' if d <= TRIGGER_DIST else f'아군이 {d - TRIGGER_DIST:.0f}m 더 다가가면 기동'}"
        )
    elif SCENARIO != "far" and CLOSE_PLAYER_START:
        cfg.update(
            {
                "blStartX": CLOSE_PLAYER_START[0],
                "blStartY": CLOSE_PLAYER_START_Y,
                "blStartZ": CLOSE_PLAYER_START[1],
            }
        )
    es = ENEMY_START if SCENARIO == "far" else CLOSE_ENEMY_START
    if es and not (SCENARIO != "far" and CLOSE_RANDOM_START):
        cfg.update(
            {
                "rdStartX": es[0],
                "rdStartY": START_Y if SCENARIO == "far" else CLOSE_START_Y,
                "rdStartZ": es[1],
            }
        )
    print(
        f"[초기화] /init 요청 받음 → 시작 위치 전달: {cfg.get('rdStartX')}, {cfg.get('rdStartY')}, {cfg.get('rdStartZ')} (적)"
        + (
            f" / {cfg['blStartX']}, {cfg['blStartY']}, {cfg['blStartZ']} (우리)"
            if "blStartX" in cfg
            else " / 우리 전차는 기본 위치"
        )
    )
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
            print(
                f"[확인] time={d.get('time')}, enemyPos={d.get('enemyPos')}, "
                f"enemyBodyX={d.get('enemyBodyX')}, enemySpeed={d.get('enemySpeed')}"
            )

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
        fall_y = (
            TERRAIN.height(float(ex), float(ez)) - FALL_DROP
            if TERRAIN and TERRAIN.inside(float(ex), float(ez))
            else FALL_Y
        )
        if ey is not None and float(ey) < fall_y:
            if not S.fallen:
                S.fallen = True
                TRUTH_F.flush()
                print(
                    f"⚠ [추락] t={sim_t:.1f}s 적 높이 y={float(ey):.1f} (위치 {float(ex):.1f}, {float(ez):.1f}) → "
                    "맵 밖으로 떨어짐. 이후 기록·목격 중단. Ctrl+C 후 시뮬레이터를 다시 시작하세요"
                )
            return jsonify({"status": "success", "message": "enemy fallen", "control": ""})

        TRUTH_W.writerow(
            {
                "segment": S.segment,
                "sim_time": _f(sim_t),
                "wall_time": _f(time.time()),
                "enemy_x": _f(ex),
                "enemy_y": _f(ey),
                "enemy_z": _f(ez),
                "enemy_heading": _f(heading),
                "enemy_speed": _f(speed),
                "player_x": _f(px),
                "player_z": _f(pz),
                "behavior": (S.ctrl["behavior"] if S.ctrl else "")
                if SCENARIO == "far"
                else ("moving" if S.triggered else "waiting"),
                "scenario": SCENARIO,
                "enemy_turret_raw": _f(S.enemy_turret_raw),
                "enemy_turret_world": _f(turret_world()),
                "player_heading": _f(S.player_body),
                "dist_to_player": _f(dist_to_player()),
                "aim_err": _f(aim_err()),
                "move_err": _f(move_err(heading)),
                "triggered": int(S.triggered),
            }
        )
        S.n_truth += 1
        if S.n_truth % 20 == 0:
            TRUTH_F.flush()
        diag_update(sim_t, ex, ez, heading, speed)

        if sim_t >= S.next_obs_t:
            observe(sim_t, float(ex), float(ez), heading, speed)
            S.next_obs_t += OBS_INTERVAL
            while S.next_obs_t <= sim_t:  # 수신이 끊겼다 오면 밀린 목격은 건너뜀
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
    return (
        f"차체방향-이동방향 차이 중앙값 {med_err:.0f}° ({ok}), enemySpeed÷실제속력(m/s) 중앙값 {r}"
    )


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
        return idle_cmd()  # 빈 명령: STOP 을 보내면 키보드 입력을 덮어써서 안 움직임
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
    sign = S.drv.d_sign or 1  # 같은 전차 종류 → 적에서 확인한 D 키 방향을 그대로 씀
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
    warn = (
        "  ⚠ 적 서버(5100)가 불리지 않음 → README '적이 안 움직일 때'"
        if S.n_info > 20 and S.n_enemy == 0
        else ""
    )
    if S.n_info == 0 and S.n_enemy > 20:
        warn += (
            "  ⚠ /info 가 안 들어옴 → 시뮬레이터 Run > Log Mode 켜기, Request Port 5000 확인"
            f" (5000 포트 요청: {PLAYER_HITS or '없음'})"
        )
    if SCENARIO == "far":
        out = f"범위 밖 {100 * S.n_out / max(S.n_enemy, 1):.1f}% | {cover_text()}"
    else:
        d, ae, me_ = dist_to_player(), aim_err(), move_err(S.enemy_body)
        out = (
            f"{'기동 중' if S.triggered else '대기'} | 아군 거리 {d:.0f}m"
            if d is not None
            else "아군 위치 없음"
        )
        if ae is not None:
            out += f" | 포탑-아군 각 {ae:.0f}°"
        if me_ is not None:
            out += f" | 차체-아군 각 {me_:.0f}°"
        if (
            SCENARIO == "close_noaim"
            and S.triggered
            and ae is not None
            and min(ae, me_ or 180) < NOAIM_MIN_DEG
        ):
            out += f"  ⚠ 아군 쪽을 {NOAIM_MIN_DEG:.0f}° 안으로 향함"
    return (
        f"[상태] /info {S.n_info}회 | 적 서버 요청 {S.n_enemy}회 | 적 위치 {pos} ({b}) {out} | "
        f"목격 {S.obs_idx}회 | {diag_text()}{warn}"
    )


if __name__ == "__main__":
    servers = [serve(player, PLAYER_PORT), serve(enemy, ENEMY_PORT)]
    print(f"우리 전차 서버 {PLAYER_PORT}, 적 서버 {ENEMY_PORT} 실행 중. 기록 폴더: {RUN_DIR}")
    print(f"시나리오: {SCENARIO}")
    if SCENARIO == "far":
        print(
            f"적 이동 범위 'ㄴ'자 {[(round(x), round(z)) for x, z in DRIVE_POLY]}, 포탑 좌우 ±{SWEEP_DEG:.0f}° 왕복"
        )
        for nm, p in (("출발", PLAYER_START), ("도착", PLAYER_GOAL)):
            if p:
                gap = poly_gap(p)
                print(
                    f"아군 {nm} {p} ↔ 적 구역 최소 거리 {gap:.1f}m"
                    + (
                        ""
                        if gap >= MIN_PLAYER_GAP - 0.5
                        else f"  ⚠ {MIN_PLAYER_GAP:.0f}m 보다 가까움"
                    )
                )
        print(
            f"목표 후보: 25m 칸 {len(TARGETS)}개 ({sum(len(v) for v in TARGETS.values()) * PLAN_RES**2:.0f} m²). "
            f"제외: 경사 {SLOPE_HARD:.0f}° 초과·물·능선 위(주변보다 {RIDGE_REL}m 넘게 높은 곳)"
            if FAR_TERRAIN
            else "지형 높낮이 무시 (FAR_USE_TERRAIN = False) → 능선 포함 구역 전체"
        )
    else:
        how = (
            "아군 쪽으로 접근, 포탑은 아군 조준"
            if SCENARIO == "close_aim"
            else "아군과 비스듬히 지나감, 포탑은 차체 정면"
        )
        start_txt = (
            f"무작위 (적-아군 {CLOSE_START_DIST[0]:.0f}~{CLOSE_START_DIST[1]:.0f}m, 시뮬레이터를 다시 시작할 때마다 새로 뽑음)"
            if CLOSE_RANDOM_START
            else f"적 {CLOSE_ENEMY_START} / 아군 {CLOSE_PLAYER_START}"
        )
        print(f"아군이 {TRIGGER_DIST:.0f}m 안에 들어오면 기동 ({how}). 시작 위치: {start_txt}")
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
