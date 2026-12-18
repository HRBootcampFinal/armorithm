# ============================================================
# 셀36-19: experiments/planning/m3/sim_stage3.py  (M3 시뮬레이터 주행: 달리다 적과 마주침 -> 불리 판단 -> 적이 쏘기 전에 진지로 / 안 되면 회피)
#  - M3 규칙 (다시 정함)
#      적은 늘 우리를 겨눌 수 있는 자리 / 불리 = T우리 = T적 + 한 틱(0.55초)
#      1순위: 적이 조준 끝내고 쏘기 전에 진지(적에게 안 보이는 자리)로 숨기
#      2순위: 그 시간 안에 갈 진지가 없으면 적 조준이 더 오래 걸리는 방향으로 회피 -> 매 틱 다시 판단
#      성공 = 적 발사 0발 + 끝에 3점 모두 숨음 (적은 우리가 보일 때만 쏨, 실제 명중 여부는 참고 기록)
#  - 시험 환경 (Versus 모드)
#      우리 위치·포탑: /get_action 의 position, turret (x = 좌우, y = 위아래, 셀37)
#      적 정답지: 적 서버(셀23-10) http://127.0.0.1:5100/state  /  우리 정답지: 이 서버 /state (적 서버가 읽음)
#  - 흐름 (단계 = phase)
#      대기  : 장애물·적 자리를 받으면 결투 준비(시야 지도, 셀39) -> 배치 자동 맞춤 -> 우리 포탑을 그 방향으로 -> 출발
#      주행  : 목적지 방향 A* 경로, 매 틱 '적에게 보이나' (시야 지도 = 장애물 + 지형)
#      교전  : 보인 틱부터 매 틱 결투 판단(decide) -> 고른 계획의 이번 틱 명령을 보냄
#              (진지: 3점 숨으면 정지 / 회피: 다음 틱에 다시 판단)
#      도착  : 멈추면 성적표
#  - 36-5에서 바뀐 점
#      q) 시야 = 결투 시야 지도(VisField: 장애물 + 지형) -> 적 서버에 알려 주는 '보임'도 같은 기준
#      r) 장애물과 적 자리를 알면 대기 단계에서 DuelPlanner 한 번 준비 (약 0.5초)
#      s) 배치 자동 맞춤: 경로를 따라 '처음 보이는 지점'을 시야 지도로 미리 찾고,
#         그 지점에서 T적(적 처음 포신 기준)을 계산 -> T우리 = T적 + 0.55초가 되게 우리 포신 처음 방향을 정함
#      t) 발견 틱에 바로 판단 (30 ms 안팎) -> 기다리는 STOP 틱 없음
#      u) 보이는 동안·숨기 전까지 매 틱 다시 판단 (적 포신이 실제로 어디를 향하는지 매번 다시 읽음)
#         -> 지금 계획이 여전히 '쏘기 전에 숨음'이고 새 계획보다 여유가 0.5초 넘게 나쁘지 않으면 그대로 (왔다갔다 방지)
#      v) 성적표에 판단 기록(틱마다 선택·예상 숨음·예상 적 발사) + 배치 맞춤 값
#      x) 회피 중 적 발사 예상이 거의 같으면 하던 방향 유지 / 숨기 전에 적이 쏘면 바로 실패로 끝냄
#      w) 차체 방향 계산: '움직인 방향이 차체와 90° 안이면 전진, 아니면 후진'으로 판단
#         (달리는 중에 바로 S(후진)를 보내면 한동안 앞으로 미끄러짐 -> 예전 방식은 차체가 180° 뒤집혀 계산됐음)
#      - 배치표: A(적이 경사 때문에 못 겨누는 자리)는 뺌 / P1~P3 = 적이 겨눌 수 있는 자리 (셀38로 확인)
#  - 36-6에서 바뀐 점 (P1 시험: 시속 14로 좁은 언덕 그림자에 들어갔는데, 숨은 걸 늦게 알고 STOP -> 지나쳐 멈춰서 다시 보임)
#      y) 미리 브레이크: 숨기 계획 중에는 '지금 STOP을 보내면 멈출 자리'가 3점 모두 가려질 때 STOP (셀39-2 hide_stop_now)
#      z) 멈춘 뒤 3점이 다 가려졌으면 끝, 아니면(지나침) 다시 교전으로 돌아가 판단 (36-6은 바로 실패 처리)
#  - 36-7에서 바뀐 점 (P1 시험: 14.7초에 중심은 숨었는데, 더 좋은 자리로 옮기다 시선 줄(나무 틈)에 들어가 맞음)
#      a) 숨은 뒤 판단은 셀39-3 규칙: 궤적 중심이 한 번도 안 보이는 계획만 (폭 ±1 m까지 안 보이는 길 먼저), 없으면 제자리 정지
#      b) 숨은 상태에서는 지금 숨기 계획이 여전히 '가능 + 안 보이는 길'이면 바꾸지 않음 (17.9초처럼 전진 -> 후진 뒤집기 방지)
#      c) 제자리 정지로 멈췄는데 폭 전체가 안 숨었으면 '중심만 숨음'으로 끝냄 (다시 나가면 맞으니까)
#      d) 발견 예상 지점 = 처음 보이는 곳 + 반 틱 동안 가는 거리 (틱 0.55초마다만 보니 실제 발견은 평균 반 틱 늦음)
#         (36-7: 예상 (120, 25) / 실제 (120, 29.7) -> 불리 차이가 +0.55가 아니라 +0.43이었음)
#      e) 성공 판정 '숨음' = 3점 + 그 사이 1 m 간격 (셀39-3 h, 3점 기준보다 엄격)
#      f) 브레이크 중 속도 = 2 × 틱 평균 - 이전 속도 (평균만 쓰면 이미 멈췄는데 '아직 2.5로 달림'으로 보고 계획을 잘못 바꿈)
#      g) 앞/뒤 판단(vsign)은 0.05 m만 움직여도 정함 (후진 출발 첫 틱 0.4 m를 '앞으로'로 보고 STOP/S 반복하던 문제)
#  - 36-8에서 바뀐 점 (P1 시험: 후진 숨기를 골랐는데 0.55초 뒤 예측이 0.1초 나빠지자 회피로 바꾸고, 차체를 돌리다 맞음)
#      h) 여유 늘리기: 적 포신 처음 방향을 '적 -> 발견 예상 지점'에서 132° 벗어나게 (36-8까지 약 112°)
#         -> T적 약 3.9초 -> 약 4.4초 (+0.5초), 우리 포신은 자동으로 T우리 = T적 + 0.55 (불리 한 틱은 그대로)
#         (우리 포신이 최대 180°까지만 벗어날 수 있어서 T적은 4.5초 안쪽이어야 '정확히 한 틱 불리'를 맞출 수 있음)
#      i) 계획 고수: 하던 숨기 계획은 여유가 -0.6초보다 나빠지기 전까지 계속 (셀39-4 commit)
#         바꾸면 그 이유를 화면과 성적표에 남김
#      j) 대기 단계에서 '발견하면 숨기까지 예상 여유'를 미리 계산해서 보여 줌 (배치가 너무 빠듯한지 시작 전에 앎)
#  - 36-9에서 바뀐 점 (P4: 적도 달리다 마주침, 적은 우리를 보면 멈춰서 조준 = 정지 사격)
#      k) P4 배치: 적이 우리 앞쪽을 서쪽 -> 동쪽으로 가로지름 (포신 = 달리는 방향 90°, 미리 조준 아님)
#         적 서버(셀23-9)가 우리 '주행' 시작에 맞춰 같이 출발
#      l) 적이 달리는 동안 '보이나'는 매 틱 한 점 시야 검사(셀39-5 line_visible, 적의 지금 자리 기준)
#         (칸 지도는 적이 서 있어야 쓸 수 있음)
#      m) 발견하면 그 순간 적 자리로 '우리 근처 60 m만' 결투 준비 (약 15~40 ms)
#         적이 STOP 뒤 미끄러져 1 m 넘게 바뀌었거나, 우리가 창 가운데서 20 m 넘게 움직이면 한 번 더 준비
#      n) 배치 자동 맞춤도 두 전차가 같이 움직이는 걸로 미리 계산 (틱마다 두 자리 -> 처음 서로 보이는 틱)
#      o) 숨은 뒤 계획 고수 강화: 하던 길이 안 보이고 폭 전체가 숨는 순간이 있으면 계속 (P2: 숨은 뒤 8.9초 헤맴)
#  - 36-10에서 바뀐 점 (P4 실제 시험: 적이 차체 방향을 잘못 알아 1.6 m만 가다 섬 -> 불리 차이 +0.12초, 그래도 '성공'으로 나옴)
#      p) 발견 순간 '시험 조건 확인'을 출력·기록: 불리 차이(T우리 - T적)가 0.3초 이상인지, (P4) 적이 실제로 달리고 있었는지
#         -> 조건이 안 맞으면 결과가 성공이어도 '무효(조건 불일치)'로 표시 (성적표 valid)
#      q) (P4) 주행 중에도 매 틱 우리 포탑 목표를 다시 맞춤: '지금 서로 보인다면' T우리 = T적 + 0.55가 되게
#         (미리 계산한 발견 지점과 실제가 몇 m만 달라도 두 전차가 다 움직여서 차이가 크게 흔들림: 모의 +0.28초)
#         -> 시험 조건(정확히 한 틱 불리)을 맞추려는 것, 적 위치를 미리 아는 판단이 아님 (판단은 발견 뒤 결투 계획만 씀)
#  - 36-11에서 바뀐 점 (P2 실제 시험: 중심이 숨자마자 잘 하던 후진을 버리고 목표를 바꿈)
#      r) 하던 계획을 다시 흉내 낼 때 지금 향하는 경로점 번호(plan_wi)를 넘김 (셀39-8)
#  - 36-12에서 바뀐 점 (손으로 고른 P1~P4 말고 처음 보는 자리에서도 되는지 시험)
#      s) 배치 이름 R<번호> (예: R17) -> 우리·적 자리를 랜덤으로 만든 배치 (셀40, 같은 번호 = 같은 배치)
#         명령 만들기: python -m tank_autonomy.decide.planning.m3.random_place
#  - 36-13에서 바뀐 점 (M3 규칙 변경: '안 보이는 아무 데'가 아니라 '정해 둔 진지 좌표'까지 안 들키고 가기)
#      t) 기본 = 진지 방식 (셀41): 발견 틱에 진지와 경로를 정하고, 숨은 뒤에도 진지 좌표까지 계속 감
#         성공 = 진지 2 m 안에 정지 + 발사 0발 + 폭 전체가 한 번 숨은 뒤 다시 안 보임
#         실패 종류(outcome): shot / reexposed / not_arrived / no_checkpoint
#      u) 예전 방식(폭 전체가 숨는 아무 자리)은 배치 이름 뒤에 old: python -m experiments.planning.m3.sim_stage3 P2 old
#      v) 차체 방향 계산에 회전 세기를 곱함 (진지 방식은 작은 각도를 작은 세기로 돎)
#  - 36-14에서 바뀐 점 (R332 실제 시험: 발견 틱에 진지 계산 4.2초 -> 그동안 W인 채로 55 m를 감 + 먼 진지로 출발했다 맞음)
#      w) 계산과 주행 분리: 발견 틱부터 예전 방식 '숨기'가 바로 운전, 진지 계산은 별도 process
#         (thread 로 해 봤더니 GIL 때문에 숨기 판단 76 ms -> 1.6초로 밀림)
#         계산이 끝나면 그때 상태에서 다시 확인하고, 안 맞고 갈 수 있을 때만 진지로 전환 (셀41-1)
#         먼저 숨어 버렸으면 선 자리에서 진지를 한 번 더 계산
#      x) 성공 3등급 (outcome): cp_unseen 안 들키고 진지 도착 / cp_seen 들켰지만 안 맞고 진지 도착 / hidden_only 진지는 못 갔지만 안 맞고 숨음
#         실패: shot 적이 쏨 / not_hidden 안 맞았지만 숨지도 못함
#  - 36-15에서 바뀐 점 (랜덤 배치 실제 시험: 우리·적 전차가 화면에 아예 안 나옴)
#      y) 원인: 시작 높이 y를 어디든 10으로 보냄 -> 땅이 14~16 m인 자리에서는 전차가 땅속에 생김 (P1~P4는 우연히 낮은 땅)
#         고침: /init 의 시작 높이 = 그 자리 DEM 높이 + SPAWN_CLEAR
#  - 36-16에서 바뀐 점 (규칙: 시나리오상 체크포인트에 반드시 도착해야 함)
#      z1) 성공 = cp_unseen, cp_seen 만. hidden_only 는 '생존, 진지 미도착' 실패
#      z2) 진지로 가는 동안 매 틱 앞을 흉내 내 봄 (R45093: 차체 끝이 보이기 시작하고 2.3초를 그대로 가속하다 들켜 피격)
#          들킬 것 같으면 STOP -> 그 자리를 빼고 다시 계산 (숨은 채면 선 자리에서, 이미 보이면 숨기부터), 최대 MAX_REPLAN 번
#      z3) 폭 전체는 못 숨고 중심만 숨은 채 섰어도 끝내지 않고 진지를 계산해 봄
#      z4) 조우 후 제한 45초 -> EPISODE_LIMIT (R48564: 6 m 남기고 시간 초과)
#  - 36-17에서 바뀐 점 (시뮬레이터 영상 R48564: 숨은 뒤 30초를 서 있음)
#      z5) 계산 process 2개: 1개일 때는 조우 순간 시작한 계산이 끝날 때까지 '숨은 자리에서의 계산'이 줄을 섰음
#  - 36-18에서 바뀐 점
#      z6) 도착 = 진지 2 m 안, 또는 5 m 안 + 선 자리에서 차체 전체가 안 보임 (위치 맞추느라 쓰는 시간을 줄임, 셀41-5 k)
#  - 결과: logs/M3/18_sim3_<경우>_<시각>.csv (틱마다) + .json (요약)
#  - 실행: 적 서버 먼저 (화면에 나오는 명령) -> python -m experiments.planning.m3.sim_stage3 P1
# ============================================================
import csv
import itertools
import json
import logging
import math
import signal
import sys
import time
import urllib.request
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime

from flask import Flask, jsonify, request

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.config import LOGS_DIR
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.common.terrain import get_terrain
from tank_autonomy.decide.planning.m3 import checkpoint_plan as cpm
from tank_autonomy.decide.planning.m3 import duel
from tank_autonomy.decide.planning.m3.duel import DuelPlanner, EnemyState, TankState

# ---------------- 시험 설정 (배치) ----------------
#  blue / red : 우리 출발, 적 자리 (x, y, z) - y는 시뮬레이터가 지형에 맞춤
#  enemy_yaw  : 적 포신 처음 좌우 (적 -> 발견 예상 지점 방향에서 132° 벗어나게 = 조준 약 4.4초, 36-9)
#               P1: 방향 231.9° - 132 = 100 / P2: 248.2° - 132 = 116 / P3: 220.4° - 132 = 88
#  enemy_goal : (P4만) 적이 달려갈 목표 -> 있으면 '달리는 적' (포신 = 달리는 방향, 우리를 보면 멈춤)
#               P4: (180,100) -> (280,100) 동쪽 / 모의: 출발 약 3.3초 뒤 우리 (120, 23~25) 적 (185~190, 100)에서 서로 발견
#                   적 -> 우리 방향 = 적 포신(90°)에서 130~134° (적 조준 약 4.4초)
#                   (적 출발이 0.3~1.1초 늦어도 발견 자리가 3 m 안에서만 달라지는 배치로 고름: 시야가 반짝 열렸다 닫히는 곳은 뺌)
#  우리 포신 처음 방향은 자동 (T우리 = T적 + 0.55초)
#  (셀38 확인: 세 자리 모두 적이 발견 지점의 우리를 겨눌 수 있음)
PLACEMENTS = {
    "P1": {
        "blue": (120.0, 10.0, 10.0),
        "red": (200.0, 10.0, 90.0),
        "goal": (120.0, 250.0),
        "enemy_yaw": 100.0,
        "memo": "적 (200,90) 평지 / 발견 예상 (120,25) 거리 약 103 (36-5 배치 C)",
    },
    "P2": {
        "blue": (135.0, 10.0, 10.0),
        "red": (190.0, 10.0, 60.0),
        "goal": (135.0, 250.0),
        "enemy_yaw": 116.0,
        "memo": "적 (190,60) 가까움 / 발견 예상 (135,35) 거리 약 60",
    },
    "P3": {
        "blue": (135.0, 10.0, 10.0),
        "red": (185.0, 10.0, 100.0),
        "goal": (135.0, 250.0),
        "enemy_yaw": 88.0,
        "memo": "적 (185,100) / 발견 예상 (135,19) 거리 약 95",
    },
    "P4": {
        "blue": (120.0, 10.0, 10.0),
        "red": (180.0, 10.0, 100.0),
        "goal": (120.0, 250.0),
        "enemy_yaw": 90.0,
        "enemy_goal": (280.0, 100.0),
        "memo": "둘 다 달리다 마주침: 적 (180,100) -> 동쪽으로 달림 / 발견 예상 우리 (120,23~25) 적 (185~190,100) 거리 약 100",
    },
}
PLACE = (
    sys.argv[1].upper() if len(sys.argv) > 1 and __name__ != "__mp_main__" else "P1"
)  # 계산 process 는 인자 없이 import 함
if PLACE[:1] == "R" and PLACE[1:].isdigit():  # R17 = 랜덤 배치 17번 (셀40)
    from tank_autonomy.decide.planning.m3.random_place import make_placement

    PLACEMENTS[PLACE] = make_placement(int(PLACE[1:]))
if PLACE not in PLACEMENTS:
    raise SystemExit(
        f"배치 이름은 {list(PLACEMENTS)} 또는 R<번호>: python -m experiments.planning.m3.sim_stage3 P1"
    )
CFG = PLACEMENTS[PLACE]
CP_MODE = not (len(sys.argv) > 2 and sys.argv[2].lower() == "old")  # 기본 = 진지 방식 (셀41)
CHECKPOINTS = cpm.load_checkpoints("near_map")
TEST_LABEL = f"{'진지' if CP_MODE else '불리'}_{PLACE}"
BLUE_START, RED_START, GOAL = CFG["blue"], CFG["red"], CFG["goal"]
ENEMY_GOAL = CFG.get("enemy_goal")  # 있으면 달리는 적 (P4)
MOVING = ENEMY_GOAL is not None
ENEMY_ARGS = f"{CFG['enemy_yaw']:.0f} {RED_START[0]:.0f} {RED_START[2]:.0f} 0" + (
    f" {ENEMY_GOAL[0]:.0f} {ENEMY_GOAL[1]:.0f}" if MOVING else ""
)
WINDOW_R = 60.0  # 달리는 적: 발견 순간 결투 준비 반경 (우리 근처만)
REBUILD_SLIDE = 1.0  # 적이 멈춘 자리가 준비할 때보다 이만큼 넘게 바뀌면 다시 준비
REBUILD_MOVE = 20.0  # 우리가 창 가운데서 이만큼 넘게 움직이면 다시 준비
ENEMY_STATE_URL = "http://127.0.0.1:5100/state"
SPAWN_CLEAR = 2.0  # 시작 높이 = 땅 높이 + 이만큼 (살짝 위에서 내려앉음, 36-16)
START_HEADING = 0.0  # 시작 차체 방향 (실측: 0°)
TIME_LIMIT = 60.0
EPISODE_LIMIT = 150.0  # 조우한 뒤 진지 도착까지 주는 시간 (36-17)
MAX_REPLAN = 6  # 가다가 멈추고 다시 계산하는 최대 횟수

# ---------------- 주행 규칙 (주행 단계, 36-5 그대로) ----------------
TICK = 0.55
TURN_RATE = 40.0
TURN_DEG = 12.0
BRAKE_DECEL = 40.0
WP_REACH = 3.0
STOPPED = 0.5

# ---------------- 판단 ----------------
YAW_RATE = 40.0
PITCH_UP, PITCH_DOWN = 6.0, 3.5
CMD_DELAY = 0.55  # 명령 한 틱 뒤 반영
ENEMY_REACT = 0.5
TURRET_TOL = 1.5
DISADV = 0.55  # 불리 = T우리 - T적 = 한 틱
KEEP_MARGIN = duel.KEEP_MARGIN  # 지금 계획을 유지할 여유 (새 계획보다 이만큼 넘게 나쁘면 바꿈)

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)


def _fresh():
    return {
        "phase": "대기",
        "t0": None,
        "obs": [],
        "grid": None,
        "duel": None,
        "wps": [],
        "wi": 1,
        "pos": None,
        "prev_pos": None,
        "prev_t": None,
        "heading": START_HEADING,
        "speed": 0.0,
        "last_cmd": "STOP",
        "drive": "W",
        "enemy": None,
        "detect": None,
        "result": None,
        "last_print": 0.0,
        "log": None,
        "writer": None,
        "base": None,
        "y": None,
        "turret": None,
        "pitch": None,
        "tq": ("", 0.0),
        "vis": False,
        "turret_goal": None,
        "fit": None,
        "turret_ready": False,
        "t_detect": None,
        "t_hidden": None,
        "t_safe": None,
        "plan": None,
        "plan_wi": 1,
        "decisions": [],
        "predict": None,
        "shots_seen": 0,
        "aimed_seen": False,
        "vsign": 1.0,
        "boxes": [],
        "prepared": False,
        "duel_center": None,
        "ad_w": 0.0,
        "cp_plan": None,
        "cp_wi": 1,
        "cp_stage": None,
        "cp_job": None,
        "cp_info": None,
        "cp_arrived": False,
        "t_cut": None,
        "reexposed": None,
        "cp_prev": None,
        "banned": [],
        "replans": 0,
        "center_tried": False,
    }


S = _fresh()


# ---------------- 도우미 ----------------
def _adiff(a, b):
    return (a - b + 180) % 360 - 180


def _bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def enemy_truth():
    try:
        with urllib.request.urlopen(ENEMY_STATE_URL, timeout=0.3) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:  # noqa: BLE001
        return None


def _spawn_y(p):
    """(x, y, z) 배치 자리의 시작 높이"""
    return round(float(get_terrain().heights([float(p[0])], [float(p[2])])[0]) + SPAWN_CLEAR, 2)


def _parse_obstacles(d):
    items = d.get("obstacles", d) if isinstance(d, dict) else d
    out = []
    keysets = [
        ("x_min", "x_max", "z_min", "z_max"),
        ("xMin", "xMax", "zMin", "zMax"),
        ("minX", "maxX", "minZ", "maxZ"),
    ]
    for i, o in enumerate(items if isinstance(items, list) else []):
        for ks in keysets:
            if all(k in o for k in ks):
                out.append(Obstacle(f"sim_{i:02d}", *(float(o[k]) for k in ks)))
                break
    return out


def _cmd(ws="STOP", ad="", ad_w=0.0):
    S["last_cmd"] = ad if ad else ws
    S["ad_w"] = ad_w if ad else 0.0
    if not ad and ws in ("W", "S"):
        S["drive"] = ws
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": 1.0},
            "moveAD": {"command": ad, "weight": ad_w},
            "turretQE": {"command": S["tq"][0], "weight": S["tq"][1]},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


def _send(c):
    """결투 계획의 명령(W / S / STOP / A / D)을 시뮬레이터 명령으로"""
    if c in ("A", "D"):
        return _cmd("STOP", c, 1.0)
    return _cmd(c)


def _turret_hold(goal):
    if S["turret"] is None or goal is None:
        return ("", 0.0), False
    err = _adiff(goal, S["turret"])
    if abs(err) <= TURRET_TOL:
        return ("", 0.0), True
    return ("E" if err > 0 else "Q", max(0.1, min(1.0, abs(err) / (YAW_RATE * TICK)))), False


def _aim_time(yaw_now, pitch_now, frm, to, react=0.0):
    """frm 전차가 to 를 조준 완료하는 시간 (지형: 필요 위아래 각도·경사 한계, 셀38) -> (초, 좌우 오차, 필요 위아래)"""
    T = get_terrain()
    yaw_err = abs(_adiff(_bearing(frm, to), yaw_now))
    ok, need, (_lo, _hi) = T.can_aim(frm, to)
    if not ok:
        return float("inf"), yaw_err, need
    dp = need - (pitch_now or 0.0)
    t_pitch = dp / PITCH_UP if dp > 0 else -dp / PITCH_DOWN
    return react + CMD_DELAY + max(yaw_err / YAW_RATE, t_pitch), yaw_err, need


def _update_motion(pos, now):
    if S["prev_pos"] is not None:
        dt = max(now - S["prev_t"], 1e-3)
        step = math.dist(pos, S["prev_pos"])
        avg = step / dt
        if S["last_cmd"] in ("STOP", "A", "D") and S["speed"] > avg:
            # 브레이크 중: 틱 동안 평균 속도보다 지금 속도가 더 낮음 (일정하게 줄면 지금 = 2 × 평균 - 이전, 멈췄으면 0)
            # (36-8 모의: 속도 8.3에서 STOP -> 실제로는 멈췄는데 평균 2.5로 보고, 후진 계획을 '불가'로 잘못 바꿈)
            S["speed"] = max(0.0, 2 * avg - S["speed"])
        else:
            S["speed"] = avg
        if S["last_cmd"] == "D":
            S["heading"] = (S["heading"] + TURN_RATE * S["ad_w"] * dt) % 360
        elif S["last_cmd"] == "A":
            S["heading"] = (S["heading"] - TURN_RATE * S["ad_w"] * dt) % 360
        elif step > 0.05:
            # 움직인 방향이 차체 방향과 90° 안이면 앞으로 가는 중, 아니면 뒤로 가는 중
            # (36-5까지는 '마지막 W/S 명령'으로 판단 -> 달리다 S를 보내 미끄러질 때 차체가 180° 뒤집혀 계산됨)
            # 앞/뒤(vsign)는 조금만 움직여도 정함, 차체 방향은 0.5 m 넘게 움직였을 때만 (짧으면 방향이 흔들림)
            #  (36-8 모의: 후진 출발 첫 틱은 0.4 m라 vsign이 +로 남음 -> '앞으로 가는 중'으로 보고 STOP -> S/STOP 무한 반복)
            mv = _bearing(S["prev_pos"], pos)
            fwd = abs(_adiff(mv, S["heading"])) <= 90
            S["vsign"] = 1.0 if fwd else -1.0
            if step > 0.5:
                S["heading"] = mv if fwd else (mv + 180.0) % 360
    S["prev_pos"], S["prev_t"] = pos, now


def _enemy_xz():
    e = S["enemy"]
    return None if not e or e.get("x") is None else (float(e["x"]), float(e["z"]))


def _visible(pos):
    """
    적에게 보이나 (장애물 + 지형)
      - 결투 시야 지도가 지금 적 자리로 만들어져 있으면 그 지도 (빠름)
      - 아니면(적이 달리는 중·멈추는 중) 적의 지금 자리에서 한 점 시야 검사 (셀39-5 line_visible)
    """
    ep = _enemy_xz()
    D = S["duel"]
    if D is not None and (ep is None or math.dist(ep, D.enemy_pos) <= REBUILD_SLIDE):
        return D.vf.visible(pos)
    if ep is None or not S["boxes"]:
        return False
    return duel.line_visible(ep, pos, S["boxes"])


def _build_duel(pos, why):
    """달리는 적: 적의 지금 자리로 우리 근처(WINDOW_R)만 결투 준비 (셀39-5 window) / 진지 방식은 먼 진지도 봐야 해서 맵 전체"""
    ep = _enemy_xz()
    S["duel"] = DuelPlanner(
        ep, S["obs"], S["grid"], window=None if CP_MODE else (pos[0], pos[1], WINDOW_R)
    )
    S["duel_center"] = pos
    print(
        f"[결투 준비] {why}: 적 ({ep[0]:.1f}, {ep[1]:.1f}) 기준 우리 근처 {WINDOW_R:.0f} m / {S['duel'].build_ms:.0f} ms"
    )


def _hidden3(pos):
    return S["duel"] is not None and S["duel"].vf.hidden3(pos)


def _follow(pos, final_stop):
    """주행 단계 경로 따라가기 (36-5 그대로, 전진만)"""
    wps, i = S["wps"], S["wi"]
    while i < len(wps) - 1 and math.dist(pos, wps[i]) <= WP_REACH:
        i += 1
    S["wi"] = i
    tgt = wps[i]
    dist = math.dist(pos, tgt)
    last = i == len(wps) - 1
    if last and dist <= final_stop:
        return _cmd("STOP"), True
    err = _adiff(_bearing(pos, tgt), S["heading"])
    if abs(err) > TURN_DEG:
        if S["speed"] > 1.0:
            return _cmd("STOP"), False
        return _cmd("STOP", "D" if err > 0 else "A", 1.0), False
    v = S["speed"]
    if last and dist <= v * TICK + v * v / (2 * BRAKE_DECEL) + final_stop:
        return _cmd("STOP"), False
    return _cmd("W"), False


def _along(wps, s):
    """경로를 따라 s m 간 자리"""
    for a, b in itertools.pairwise(wps):
        L = math.dist(a, b)
        if s <= L:
            f = s / L if L > 0 else 0.0
            return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
        s -= L
    return wps[-1]


def _plan_to(start, goal):
    r = astar(S["grid"], start, goal)
    return smooth_path(S["grid"], r.cells, start, goal) if r.found else [start, goal]


def _log_open():
    d = LOGS_DIR / "M3"
    d.mkdir(parents=True, exist_ok=True)
    S["base"] = d / f"18_sim3_{TEST_LABEL}_{datetime.now():%m%d_%H%M%S}"
    S["log"] = open(str(S["base"]) + ".csv", "w", newline="", encoding="utf-8-sig")  # noqa: SIM115
    S["writer"] = csv.writer(S["log"])
    S["writer"].writerow(
        ["t", "x", "z", "heading", "speed", "phase", "cmd", "visible", "e_yaw", "e_pitch", "plan"]
    )


# ---------------- 대기: 결투 준비 + 배치 자동 맞춤 ----------------
def _prepare(pos):
    """적 자리를 알면 시야 지도 준비 -> 경로를 따라 처음 보이는 지점 -> 우리 포탑 방향 정하기"""
    e = S["enemy"]
    ep = (e["x"], e["z"])
    S["duel"] = DuelPlanner(ep, S["obs"], S["grid"])
    D = S["duel"]
    print(
        f"[결투 준비] 적 ({ep[0]:.1f}, {ep[1]:.1f}) 기준 시야 지도 {D.vf.ms:.0f} ms (보이는 칸 {D.vf.vis.mean() * 100:.0f}%)"
    )
    # 경로를 0.5 m씩 따라가며 처음 보이는 지점
    S["wps"], S["wi"] = _plan_to(pos, GOAL), 1
    det, s0, s_acc = None, 0.0, 0.0
    for a, b in zip(S["wps"][:-1], S["wps"][1:]):
        L = math.dist(a, b)
        n = max(1, int(L / 0.5))
        for k in range(n + 1):
            p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if D.vf.visible(p):
                det, s0 = p, s_acc + L * k / n
                break
        if det:
            break
        s_acc += L
    if det is not None:
        # 틱(0.55초)마다만 보니 실제 발견은 처음 보이는 곳보다 평균 반 틱 뒤 (그때 속도 = 출발부터 가속한 속도)
        v0 = min(duel.FWD_MAX, math.sqrt(2 * duel.FWD_ACC * s0))
        later = _along(S["wps"], s0 + v0 * TICK / 2)
        if D.vf.visible(later):
            print(
                f"[배치 맞춤] 처음 보이는 곳 ({det[0]:.1f}, {det[1]:.1f}) 속도 약 {v0:.1f} -> 반 틱 뒤 ({later[0]:.1f}, {later[1]:.1f})를 발견 예상으로"
            )
            det = later
    if det is None:
        print("[배치 맞춤] 경로에서 적에게 보이는 지점이 없음 -> 배치 확인 필요 (포탑은 0°)")
        S["turret_goal"] = 0.0
        return
    t_e, ye, pe = _aim_time(e.get("turret_yaw") or 0.0, e.get("turret_pitch"), ep, det, ENEMY_REACT)
    if t_e == float("inf"):
        print(
            f"[배치 맞춤] 적이 발견 지점 ({det[0]:.1f}, {det[1]:.1f})을 겨눌 수 없음 (경사) -> 이 배치는 M3에 안 맞음"
        )
    # T우리 = 0.55 + max(좌우 오차/40, 위아래 시간) = T적 + 0.55 -> 좌우 오차 = 40 × T적 (최대 180°)
    T = get_terrain()
    want_err = min(180.0, YAW_RATE * t_e) if t_e != float("inf") else 180.0
    brg = _bearing(det, ep)
    S["turret_goal"] = (brg + want_err) % 360
    t_u, _yu, _pu = _aim_time(S["turret_goal"], 0.0, det, ep)
    S["fit"] = {
        "detect_pred": [round(det[0], 1), round(det[1], 1)],
        "T_enemy_pred": round(t_e, 2),
        "T_us_pred": round(t_u, 2),
        "our_turret": round(S["turret_goal"], 1),
        "enemy_turret": e.get("turret_yaw"),
        "dist": round(math.dist(det, ep), 1),
        "enemy_pitch_need": round(pe, 2),
        "enemy_can_aim": T.can_aim(ep, det)[0],
    }
    # 발견 예상 지점에서 바로 판단하면 여유가 얼마나 되나 (그때 속도 = 출발부터 가속, 적 포신 = 처음 방향)
    v_det = min(duel.FWD_MAX, math.sqrt(2 * duel.FWD_ACC * max(s0, 0.0)))
    pre, _, _ = D.decide(
        TankState(det[0], det[1], START_HEADING, v_det, "W"),
        EnemyState(ep[0], ep[1], e.get("turret_yaw") or 0.0, e.get("turret_pitch") or 0.0, 0.0),
    )
    slack = None if pre.t_hidden is None or t_e == float("inf") else t_e - pre.t_hidden
    S["fit"]["first_plan"], S["fit"]["slack_pred"] = (
        pre.plan.label,
        None if slack is None else round(slack, 2),
    )
    print(
        f"[배치 맞춤] 발견하면: {pre.plan.label} / 예상 숨음 {'-' if pre.t_hidden is None else f'{pre.t_hidden:.1f}초'} "
        f"vs 적 조준 약 {t_e:.1f}초 -> 예상 여유 {'-' if slack is None else f'{slack:+.1f}초'}"
    )
    print(
        f"[배치 맞춤] 발견 예상 ({det[0]:.1f}, {det[1]:.1f}) 거리 {math.dist(det, ep):.0f} / "
        f"T적 {t_e:.2f}초 (적 포신 {e.get('turret_yaw'):.0f}° -> {ye:.0f}° 돌림) / "
        f"우리 포신 {S['turret_goal']:.0f}° -> T우리 {t_u:.2f}초 (차이 {t_u - t_e:+.2f}, 목표 +{DISADV})"
    )


def _prepare_moving(pos):
    """
    P4 (둘 다 달림): 우리와 적이 같이 출발한다고 보고 틱마다 두 자리를 계산 -> 처음 서로 보이는 틱 = 발견 예상
      - 우리: 경로를 따라 정지에서 가속 (FWD_ACC) / 적: 한 틱 늦게 출발 (우리 '주행'을 보고 출발), 같은 가속, 목표 방향 직진
      - 그때 T적(적 포신 = 달리는 방향) 계산 -> 우리 포신 = T우리 = T적 + 0.55 / 적이 멈출 자리로 예상 여유도 계산
    """
    e = S["enemy"]
    ep0 = (float(e["x"]), float(e["z"]))
    S["wps"], S["wi"] = _plan_to(pos, GOAL), 1

    def s_of(t):
        return (
            0.5 * duel.FWD_ACC * t * t
            if t < duel.FWD_MAX / duel.FWD_ACC
            else duel.FWD_MAX**2 / (2 * duel.FWD_ACC)
            + duel.FWD_MAX * (t - duel.FWD_MAX / duel.FWD_ACC)
        )

    L = math.dist(ep0, ENEMY_GOAL)
    det = None
    for k in range(1, 80):
        t = k * TICK
        us = _along(S["wps"], s_of(t))
        se = min(L, s_of(max(0.0, t - TICK)))
        en = (
            ep0[0] + (ENEMY_GOAL[0] - ep0[0]) * se / L,
            ep0[1] + (ENEMY_GOAL[1] - ep0[1]) * se / L,
        )
        if duel.line_visible(en, us, S["boxes"]):
            det = (t, us, en, math.sqrt(2 * duel.FWD_ACC * max(se, 0.0)))
            break
    if det is None:
        print("[배치 맞춤] 두 전차가 서로 보이는 틱이 없음 -> 배치 확인 필요 (포탑은 0°)")
        S["turret_goal"] = 0.0
        return
    t, us, en, ve = det
    t_e, ye, _pe = _aim_time(e.get("turret_yaw") or 0.0, e.get("turret_pitch"), en, us, ENEMY_REACT)
    want_err = min(180.0, YAW_RATE * t_e) if t_e != float("inf") else 180.0
    S["turret_goal"] = (_bearing(us, en) + want_err) % 360
    t_u, _, _ = _aim_time(S["turret_goal"], 0.0, us, en)
    # 적이 STOP 뒤 미끄러져 설 자리 (제동 거리)에서 결투를 미리 돌려 예상 여유
    hd = math.radians(_bearing(ep0, ENEMY_GOAL))
    slide = ve * ve / (2 * duel.BRAKE_DEC)
    en_stop = (en[0] + slide * math.sin(hd), en[1] + slide * math.cos(hd))
    v_us = min(duel.FWD_MAX, duel.FWD_ACC * t)
    Dp = DuelPlanner(en_stop, S["obs"], S["grid"], window=(us[0], us[1], WINDOW_R))
    pre, _, _ = Dp.decide(
        TankState(us[0], us[1], START_HEADING, v_us, "W"),
        EnemyState(
            en_stop[0], en_stop[1], e.get("turret_yaw") or 0.0, e.get("turret_pitch") or 0.0, 0.0
        ),
    )
    slack = None if pre.t_hidden is None or t_e == float("inf") else t_e - pre.t_hidden
    S["fit"] = {
        "detect_pred": [round(us[0], 1), round(us[1], 1)],
        "enemy_pred": [round(en[0], 1), round(en[1], 1)],
        "t_pred": round(t, 2),
        "T_enemy_pred": round(t_e, 2),
        "T_us_pred": round(t_u, 2),
        "our_turret": round(S["turret_goal"], 1),
        "enemy_turret": e.get("turret_yaw"),
        "dist": round(math.dist(us, en), 1),
        "first_plan": pre.plan.label,
        "slack_pred": None if slack is None else round(slack, 2),
    }
    print(
        f"[배치 맞춤] 둘 다 달림: 출발 {t:.1f}초 뒤 우리 ({us[0]:.1f}, {us[1]:.1f}) 속도 {v_us:.1f} / "
        f"적 ({en[0]:.1f}, {en[1]:.1f}) 속도 {ve:.1f}에서 서로 발견 예상 (거리 {math.dist(us, en):.0f})"
    )
    print(
        f"[배치 맞춤] 발견하면: {pre.plan.label} / 예상 숨음 {'-' if pre.t_hidden is None else f'{pre.t_hidden:.1f}초'} "
        f"vs 적 조준 약 {t_e:.1f}초 -> 예상 여유 {'-' if slack is None else f'{slack:+.1f}초'}"
    )
    print(
        f"[배치 맞춤] T적 {t_e:.2f}초 (적 포신 {e.get('turret_yaw') or 0:.0f}° -> {ye:.0f}° 돌림) / "
        f"우리 포신 {S['turret_goal']:.0f}° -> T우리 {t_u:.2f}초 (차이 {t_u - t_e:+.2f}, 목표 +{DISADV})"
    )


# ---------------- 교전: 매 틱 결투 판단 ----------------
def _tank_state(pos):
    sp = S["speed"] * S["vsign"]  # + 앞으로 / - 뒤로 (실제 움직인 방향 기준)
    return TankState(pos[0], pos[1], S["heading"], sp if S["speed"] > 0.3 else 0.0, S["last_cmd"])


def _enemy_state(now):
    e = S["enemy"]
    ago = (now - e["t_seen"]) if e.get("t_seen") else None
    return EnemyState(e["x"], e["z"], e.get("turret_yaw") or 0.0, e.get("turret_pitch") or 0.0, ago)


def _decide(pos, t, now):
    """결투 판단 -> 이번 틱에 보낼 명령"""
    D = S["duel"]
    st, en = _tank_state(pos), _enemy_state(now)
    best, results, ms = D.decide(st, en, first_cmd=S["last_cmd"])
    cur = S["plan"]
    if (
        cur is not None and cur.plan.kind == "hide" and not D.vf.visible(pos)
    ):  # 숨은 상태: 지금 계획이 안 보이는 길이면 그대로
        again = D._eval(st, en, cur.plan, S["last_cmd"], S["plan_wi"])  # 하던 경로점부터 (36-12)
        # 36-10: '끝 자리 앞뒤 0.75 m까지 숨음' 검사에 아슬하게 걸려도, 길이 안 보이고 폭 전체가 숨는 순간이 있으면 계속
        #   (36-9 P2·모의 P4: 숨은 뒤 매 틱 자리를 바꾸며 차체를 돌리다 폭 전체 숨기까지 8~9초 걸림)
        #   -> 멈춘 자리가 덜 숨었으면 '도착'에서 [지나침]으로 다시 판단하면 됨
        if again.clean and (again.ok or again.t_hidden3 is not None):
            best = again
    elif (
        cur is not None and cur.plan.kind == "hide"
    ):  # 계획 고수 (셀39-4 commit): 예측 오차 안의 차이로는 안 바꿈
        best, why = D.commit(st, en, cur, best, S["last_cmd"], S["plan_wi"])
        if why:
            print(f"[계획 바꿈 {t:5.1f}초] {why}")
    elif (
        cur is not None and best.plan.kind == "evade"
    ):  # 회피 중: 적 발사가 거의 같으면 하던 방향 유지 (전진·후진 번갈아 방지)
        again = D._eval(st, en, cur.plan, S["last_cmd"], S["plan_wi"])

        def tf(c):
            return c.t_fire if c.t_fire is not None else 99.0

        if not best.ok and tf(again) >= tf(best) - 0.2:
            best = again
    if cur is None or best.plan is not cur.plan:
        S["plan_wi"] = 1
        kind = {"hide": "숨기", "evade": "회피", "hold": "정지"}[best.plan.kind]

        def f(v):
            return "-" if v is None else f"{v:.1f}초"

        print(
            f"[판단 {t:5.1f}초] {kind}: {best.plan.label} / 예상 숨음 {f(best.t_hidden)} vs 예상 적 발사 {f(best.t_fire)} "
            f"-> {'쏘기 전에 숨음' if best.ok else '못 숨음'} / 후보 {len(results)}개 {ms:.0f} ms"
        )
    S["plan"] = best
    S["decisions"].append(
        {
            "t": round(t, 2),
            "pos": [round(pos[0], 1), round(pos[1], 1)],
            "plan": best.plan.label,
            "ok": best.ok,
            "t_hidden": best.t_hidden,
            "t_fire": best.t_fire,
            "margin": round(best.margin, 2),
            "ms": round(ms, 1),
        }
    )
    c, S["plan_wi"] = duel._control(st, best.plan, S["plan_wi"], D.vf)
    return _send(c)


# ---------------- 교전: 진지 방식 (셀41) ----------------
def _cp_watch(pos, t):
    """폭 전체가 처음 숨은 시각, 그 뒤 다시 드러났는지 (틱 사이도 0.5 m 간격으로 봄)"""
    prev = S["cp_prev"] or pos
    n = max(1, math.ceil(math.dist(prev, pos) / 0.5))
    for k in range(1, n + 1):
        q = (prev[0] + (pos[0] - prev[0]) * k / n, prev[1] + (pos[1] - prev[1]) * k / n)
        if S["duel"].vf.hidden3(q):
            if S["t_cut"] is None:
                S["t_cut"] = t
                print(
                    f"[시야 끊음] {t:.1f}초 ({q[0]:.1f}, {q[1]:.1f}) / 발견 후 {t - S['t_detect']:.1f}초"
                )
        elif S["t_cut"] is not None and S["reexposed"] is None:
            S["reexposed"] = {"t": round(t, 2), "pos": [round(q[0], 1), round(q[1], 1)]}
            print(f"[재노출!] {t:.1f}초 ({q[0]:.1f}, {q[1]:.1f}) / 시야를 끊은 뒤 차체가 다시 보임")
    S["cp_prev"] = pos


POOL = None  # 진지 계산용 process (서버를 켤 때 만듦)


class _Job:
    """진지 계산을 주행과 따로 돌림 (36-15 w). poll(t) -> (끝났나, (후보 목록, info) 또는 None)"""

    def __init__(self, D, st, en, banned):
        self.f = POOL.submit(
            cpm.plan_remote, D.enemy_pos, S["obs"], S["grid"], st, en, CHECKPOINTS, banned
        )

    def poll(self, t):
        if not self.f.done():
            return False, None
        try:
            return True, self.f.result()
        except Exception as ex:  # 계산이 죽어도 주행(숨기)은 계속  # noqa: BLE001
            print(f"[진지 계산 오류] {type(ex).__name__}: {ex}")
            return True, None


def _cp_submit(D, st, en, t, banned):
    """배치 검증(셀42-1)에서는 이 함수를 '계산 시간만큼 늦게 끝나는 job'으로 바꿔 끼움"""
    return _Job(D, st, en, banned)


def _cp_request(pos, t, now):
    S["cp_job"] = _cp_submit(S["duel"], _tank_state(pos), _enemy_state(now), t, list(S["banned"]))


def _cp_start(pos, t, now):
    """발견 틱: 진지 계산을 걸어 두고, 이번 틱부터 바로 숨기"""
    S["cp_stage"], S["cp_prev"] = "hide", pos
    _cp_watch(pos, t)
    cmd = _decide(pos, t, now)
    _cp_request(pos, t, now)
    return cmd


def _cp_drive(pos, t):
    pl = S["cp_plan"]
    err = math.dist(pos, pl.goal)
    st, vf = _tank_state(pos), S["duel"].vf
    if cpm.arrived(st, S["last_cmd"], pl.goal, vf):
        S["cp_arrived"] = True
        how = "" if err <= cpm.ARRIVE_TOL else ", 완전 엄폐"
        _finish(True, pos, t, f"{pl.cp_id}번 진지 도착 (오차 {err:.1f} m{how})")
        return _cmd("STOP")
    c, w, S["cp_wi"] = cpm.control(st, pl, S["cp_wi"])
    if cpm.can_stop_here(st, pl.goal, vf):
        c, w = "STOP", 1.0
    S["decisions"].append(
        {"t": round(t, 2), "pos": [round(pos[0], 1), round(pos[1], 1)], "plan": pl.label, "cmd": c}
    )
    return _cmd("STOP", c, w) if c in ("A", "D") else _cmd(c)


def _cp_after_brake(pos, t, now):
    """들킬 것 같아 세운 뒤: 선 자리에서 다시 계산. 이미 보이는 자리면 숨기부터"""
    if _hidden3(pos) or not S["vis"]:
        S["cp_stage"], S["phase"] = "held", "교전"
        _cp_request(pos, t, now)
        return _cmd("STOP")
    S["cp_stage"], S["phase"], S["plan"] = "hide", "교전", None
    cmd = _decide(pos, t, now)
    _cp_request(pos, t, now)
    return cmd


def _cp_step(pos, t, now):
    """진지 방식 한 틱 -> 보낼 명령, None = 이번 틱은 숨기 로직이 운전"""
    _cp_watch(pos, t)
    n_shot = len((S["enemy"] or {}).get("shots") or [])
    if n_shot:
        _finish(False, pos, t, f"적이 {n_shot}발 쏨")
        return _cmd("STOP")
    stage = S["cp_stage"]
    if stage == "brake":
        return _cmd("STOP") if S["speed"] >= STOPPED else _cp_after_brake(pos, t, now)
    if stage == "go":
        pl = S["cp_plan"]
        guard = (
            S["replans"] < MAX_REPLAN
            and math.dist(pos, pl.goal) > 6.0
            and (_hidden3(pos) or not pl.ok)
        )
        bad = (
            cpm.exposure_ahead(_tank_state(pos), pl, S["cp_wi"], S["duel"], _enemy_state(now))
            if guard
            else None
        )
        if bad is not None:
            S["replans"] += 1
            S["banned"].append((round(bad[0], 1), round(bad[1], 1)))
            S["cp_stage"], S["cp_job"] = "brake", None
            print(
                f"[멈춤 {t:5.1f}초] 이대로 가면 ({bad[0]:.0f}, {bad[1]:.0f})에서 {'들킴' if pl.ok else '맞음'} -> 세우고 다시 계산 ({S['replans']}/{MAX_REPLAN})"
            )
            return _cmd("STOP")
        return _cp_drive(pos, t)
    if stage == "hide" and S["phase"] == "도착" and S["speed"] < STOPPED:
        full = _hidden3(pos)
        if full or (
            not S["vis"] and not S["center_tried"]
        ):  # 먼저 숨음 -> 선 자리에서 진지를 다시 계산
            S["center_tried"] = S["center_tried"] or not full
            S["cp_stage"], S["phase"], stage = "held", "교전", "held"
            if full:
                S["t_safe"] = t if S["t_safe"] is None else S["t_safe"]
            print(
                f"[{'완전 은폐' if full else '중심만 은폐'}] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) / 발견 후 {t - S['t_detect']:.1f}초 -> 여기서 갈 진지 계산"
            )
            _cp_request(pos, t, now)
            return _cmd("STOP")
    job = S["cp_job"]
    if job is not None:
        done, res = job.poll(t)
        if done:
            S["cp_job"] = None
            pl, why = None, "계산 오류"
            if res is not None:
                plans, S["cp_info"] = res
                why = S["cp_info"].get("why")
                pl = cpm.CheckpointPlanner(S["duel"], CHECKPOINTS).revalidate(
                    plans, _tank_state(pos), _enemy_state(now)
                )
            if pl is not None:
                S["cp_plan"], S["cp_wi"], S["cp_stage"], S["phase"] = pl, 1, "go", "교전"
                how = (
                    "안 들키고"
                    if pl.ok
                    else "차체 끝만 잠깐 비치고"
                    if pl.brief
                    else "들키더라도 안 맞고 가장 빨리"
                )
                print(f"[판단 {t:5.1f}초] {pl.label} / {how} / 예상 도착 {pl.t_arrive:.1f}초")
                return _cp_drive(pos, t)
            print(
                f"[판단 {t:5.1f}초] 지금 안 맞고 갈 수 있는 진지 없음 ({why})"
                + ("" if stage == "held" else " -> 숨기 계속")
            )
            if stage == "held":
                if S["banned"]:  # 빼 둔 자리 때문에 길이 없을 수 있음 -> 한 번은 다 열고
                    S["banned"], S["replans"] = [], MAX_REPLAN - 1
                    _cp_request(pos, t, now)
                    return _cmd("STOP")
                _finish(False, pos, t, "안 맞고 갈 수 있는 진지가 없음")
                return _cmd("STOP")
    return _cmd("STOP") if stage == "held" else None


def _outcome(pos, shots):
    if shots:
        return "shot"
    if S["cp_arrived"]:
        return "cp_unseen" if S["t_cut"] is not None and S["reexposed"] is None else "cp_seen"
    if _hidden3(pos) and S["speed"] < 1.0:
        return "hidden_only"
    return "not_hidden"


def _finish(ok, pos, t, why):
    S["phase"] = "끝"
    e = S["enemy"] or {}
    outcome = None
    if CP_MODE and S["t_detect"] is not None:
        outcome = _outcome(pos, e.get("shots") or [])
        ok = outcome in ("cp_unseen", "cp_seen")  # 진지에 도착해야 성공 (36-17)
        why = {"cp_unseen": "안 들키고 ", "cp_seen": "들켰지만 안 맞고 "}.get(outcome, "") + why
    S["result"] = {
        "label": TEST_LABEL,
        "source": "ground_truth(적 서버 /state)",
        "success": ok,
        "reason": why,
        "time": round(t, 2),
        "stop_pos": pos,
        "enemy": [e.get("x"), e.get("z")],
        "fit": S["fit"],
        "detect": S["detect"],
        "predict": S["predict"],
        "exposure_real": None
        if S["t_hidden"] is None or S["t_detect"] is None
        else round(S["t_hidden"] - S["t_detect"], 2),
        "safe_real": None
        if S["t_safe"] is None or S["t_detect"] is None
        else round(S["t_safe"] - S["t_detect"], 2),
        "enemy_t_seen": e.get("t_seen"),
        "enemy_t_aimed": e.get("t_aimed"),
        "enemy_t_yaw_aimed": e.get("t_yaw_aimed"),
        "enemy_shots": e.get("shots") or [],
        "enemy_bullets": e.get("bullets") or [],
        "decisions": S["decisions"],
    }
    if CP_MODE:
        pl = S["cp_plan"]
        S["result"].update(
            {
                "outcome": outcome,
                "cp_info": S["cp_info"],
                "checkpoint": None
                if pl is None
                else {
                    "id": pl.cp_id,
                    "goal": list(pl.goal),
                    "error_m": round(math.dist(pos, pl.goal), 2),
                },
                "cut_real": None
                if S["t_cut"] is None or S["t_detect"] is None
                else round(S["t_cut"] - S["t_detect"], 2),
                "reexposed": S["reexposed"],
            }
        )
    with open(str(S["base"]) + ".json", "w", encoding="utf-8") as f:
        json.dump(S["result"], f, ensure_ascii=False, indent=2)
    r = S["result"]
    valid = (S["predict"] or {}).get("valid", True)
    S["result"]["valid"] = valid
    with open(str(S["base"]) + ".json", "w", encoding="utf-8") as f:
        json.dump(S["result"], f, ensure_ascii=False, indent=2)
    tag = ("성공" if ok else "실패") + ("" if valid else " (무효: 시험 조건 안 맞음)")
    print(f"\n===== {tag}: {why} / {t:.1f}초 / 멈춘 자리 ({pos[0]:.1f}, {pos[1]:.1f}) =====")

    def f(v):
        return "-" if v is None else f"{v:.1f}초"

    print(
        f"      노출 시간(중심) {f(r['exposure_real'])} / 완전 은폐까지 {f(r['safe_real'])} / "
        f"판단 {len(S['decisions'])}번 (마지막: {S['decisions'][-1]['plan'] if S['decisions'] else '-'})"
    )
    shots = r["enemy_shots"]
    if shots:
        print(
            f"      적 발사 {len(shots)}발 (첫 발: 적이 우리를 본 뒤 {shots[0]['t_after_seen']}초) -> 숨기 전에 쐈음"
        )
    else:
        print("      적 발사 0발 -> 적이 쏘기 전에 숨음")
    print(f"[저장] {S['base']}.csv / .json\n")


# ---------------- 시뮬레이터 주소 ----------------
@app.route("/init", methods=["GET"])
def init():
    keep = (S["obs"], S["grid"], S["boxes"])
    if S["log"]:
        S["log"].close()
    S.update(_fresh())
    S["obs"], S["grid"], S["boxes"] = (
        keep  # 결투 준비(duel)는 대기 단계에서 다시 (적 포신이 바뀌었을 수 있음)
    )
    _log_open()
    print(
        f"[init] M3 시험 '{TEST_LABEL}' / 우리 {BLUE_START[0::2]} -> {GOAL} / 적 {RED_START[0::2]}"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": BLUE_START[0],
            "blStartY": _spawn_y(BLUE_START),
            "blStartZ": BLUE_START[2],
            "rdStartX": RED_START[0],
            "rdStartY": _spawn_y(RED_START),
            "rdStartZ": RED_START[2],
            "trackingMode": True,
            "detectMode": False,
            "logMode": True,
            "stereoCameraMode": False,
            "enemyTracking": False,
            "saveSnapshot": False,
            "saveLog": False,
            "saveLidarData": False,
            "lux": 30000,
            "destoryObstaclesOnHit": False,
        }
    )


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    obs = _parse_obstacles(request.get_json(force=True, silent=True) or {})
    if obs:
        S["obs"] = obs
        S["grid"] = build_grid(MapData("near_sim", 300, BLUE_START[0::2], GOAL, obs))
        S["boxes"] = duel.shrink_boxes(obs)  # 한 점 시야 검사용 (줄인 상자, 셀39-5)
        S["duel"], S["prepared"] = None, False  # 장애물이 바뀌면 시야 지도도 다시
        print(f"[장애물] {len(obs)}개 -> 격자 다시 만듦")
    return jsonify({"status": "success"})


@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True, silent=True) or {}
    now = time.time()
    try:
        pos = (float(d["position"]["x"]), float(d["position"]["z"]))
    except (KeyError, TypeError, ValueError):
        return _cmd()
    if S["t0"] is None:
        S["t0"] = now
    if S["writer"] is None:
        _log_open()
    t = now - S["t0"]
    _update_motion(pos, now)
    S["pos"] = pos
    try:
        S["y"] = float(d["position"].get("y"))
        S["turret"] = float(d["turret"]["x"]) % 360
        S["pitch"] = float(d["turret"].get("y", 0.0))
    except (KeyError, TypeError, ValueError, AttributeError):
        pass
    e = enemy_truth()
    if e and e.get("x") is not None:
        S["enemy"] = e
    vis = _visible(pos)
    S["vis"] = vis

    # 우리 포탑: 발견 전엔 맞춘 방향 유지, 발견 후엔 멈춤 (조준은 M4)
    if (
        MOVING and S["phase"] == "주행" and _enemy_xz()
    ):  # P4: 두 전차가 움직이니 매 틱 '지금 발견되면 한 틱 불리'로 다시 맞춤
        e, ep = S["enemy"], _enemy_xz()
        #   한 틱 뒤 자리로 맞춤 (포탑 명령은 한 틱 동안 반영되니까): 우리 = 차체 방향, 적 = 달리는 방향으로 속도 × 0.55초
        hu, he = (
            math.radians(S["heading"]),
            math.radians(_bearing((RED_START[0], RED_START[2]), ENEMY_GOAL)),
        )
        us1 = (pos[0] + S["speed"] * TICK * math.sin(hu), pos[1] + S["speed"] * TICK * math.cos(hu))
        ve = float(e.get("speed") or 0.0)
        en1 = (ep[0] + ve * TICK * math.sin(he), ep[1] + ve * TICK * math.cos(he))
        t_e, _, _ = _aim_time(
            e.get("turret_yaw") or 0.0, e.get("turret_pitch"), en1, us1, ENEMY_REACT
        )
        if t_e != float("inf"):
            S["turret_goal"] = (_bearing(us1, en1) + min(180.0, YAW_RATE * t_e)) % 360
    if S["t_detect"] is None:
        S["tq"], S["turret_ready"] = _turret_hold(S["turret_goal"])
    else:
        S["tq"] = ("", 0.0)

    cmd = _step(pos, t, now, vis)
    _watch_shots(t)
    if S["t_detect"] is not None and S["t_hidden"] is None and not vis:
        S["t_hidden"] = t
        print(
            f"[숨음] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) / 발견 후 {t - S['t_detect']:.1f}초 만에 적 시야에서 벗어남"
        )

    en = S["enemy"] or {}
    S["writer"].writerow(
        [
            f"{t:.2f}",
            f"{pos[0]:.2f}",
            f"{pos[1]:.2f}",
            f"{S['heading']:.1f}",
            f"{S['speed']:.2f}",
            S["phase"],
            S["last_cmd"],
            int(vis),
            en.get("turret_yaw"),
            en.get("turret_pitch"),
            S["plan"].plan.label if S["plan"] else "",
        ]
    )
    S["log"].flush()
    if now - S["last_print"] >= 1.0:
        S["last_print"] = now
        print(
            f"[{t:5.1f}초] {S['phase']} / ({pos[0]:.1f}, {pos[1]:.1f}) 차체 {S['heading']:.0f}° 속도 {S['speed']:.1f} / "
            f"명령 {S['last_cmd']} / 포탑 {S['turret'] if S['turret'] is None else round(S['turret'])}° / "
            f"적에게 {'보임' if vis else '안 보임'}"
        )
    return cmd


def _step(pos, t, now, vis):
    ph = S["phase"]
    if ph == "끝":
        return _cmd("STOP")
    if CP_MODE and S["t_detect"] is not None:
        if t - S["t_detect"] > EPISODE_LIMIT:
            _finish(False, pos, t, f"발견 후 {EPISODE_LIMIT:.0f}초 안에 진지에 못 닿음")
            return _cmd("STOP")
    elif t > TIME_LIMIT and ph != "도착":
        _finish(False, pos, t, f"제한 시간 {TIME_LIMIT:.0f}초 초과")
        return _cmd("STOP")

    if ph == "대기":
        if S["grid"] is None or not (S["enemy"] and S["enemy"].get("ready")):
            return _cmd("STOP")
        if not S["prepared"]:
            S["prepared"] = True
            if MOVING:
                _prepare_moving(pos)  # 둘 다 달림: 만나는 틱을 미리 계산 -> 포탑 맞춤 (36-10)
            else:
                _prepare(pos)  # 결투 준비 + 배치 자동 맞춤 (한 번)
            if (
                CP_MODE and POOL is not None and not MOVING
            ):  # 계산 process 도 시야 지도를 미리 만들어 둠
                POOL.submit(cpm.plan_remote, _enemy_xz(), S["obs"], S["grid"])
            return _cmd("STOP")
        if not S["turret_ready"]:  # 우리 포탑을 맞춘 방향으로 돌린 뒤 출발
            return _cmd("STOP")
        S["phase"] = "주행"
        print(
            f"[주행 시작] 적 포신 {S['enemy'].get('turret_yaw'):.1f}° / 우리 포신 {S['turret']:.1f}° / 경로점 {len(S['wps'])}개"
        )
        return _cmd("STOP")

    if ph == "주행":
        if vis:
            if MOVING:
                _build_duel(pos, "서로 발견")  # 발견 순간 적 자리로 (적은 지금 STOP 중)
            S["t_detect"] = t
            S["phase"] = "교전"
            S["detect"] = {
                "t": round(t, 2),
                "pos": pos,
                "speed": round(S["speed"], 2),
                "heading": round(S["heading"], 1),
            }
            ep = (S["enemy"]["x"], S["enemy"]["z"])
            t_e, _ye, _pe = _aim_time(
                S["enemy"].get("turret_yaw") or 0.0,
                S["enemy"].get("turret_pitch"),
                ep,
                pos,
                ENEMY_REACT,
            )
            t_u, _yu, _pu = _aim_time(S["turret"] or 0.0, S["pitch"], pos, ep)
            S["predict"] = {
                "T_enemy": None if t_e == float("inf") else round(t_e, 2),
                "T_us": None if t_u == float("inf") else round(t_u, 2),
                "verdict": "불리" if t_e < t_u else "유리",
            }
            print(
                f"[적 발견] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) 거리 {math.dist(pos, ep):.0f} 속도 {S['speed']:.1f} / "
                f"T적 {t_e:.2f}초 vs T우리 {t_u:.2f}초 -> {S['predict']['verdict']}"
            )
            # 시험 조건 확인 (36-11): 불리 차이 0.3초 이상 + (P4) 적이 실제로 달리던 중 (출발점에서 5 m 넘게 + 속도 2 넘게)
            diff = (t_u - t_e) if t_u != float("inf") and t_e != float("inf") else None
            e = S["enemy"]
            moved = math.dist(ep, (RED_START[0], RED_START[2]))
            e_speed = float(e.get("speed") or 0.0)
            why_bad = []
            if diff is None or diff < 0.3:
                why_bad.append(
                    f"불리 차이 {'-' if diff is None else f'{diff:+.2f}'}초 (0.3초 미만)"
                )
            if MOVING and (moved < 5.0 or e_speed < 2.0):
                why_bad.append(f"적이 달리지 않음 (출발점에서 {moved:.1f} m, 속도 {e_speed:.1f})")
            S["predict"].update(
                {
                    "diff": None if diff is None else round(diff, 2),
                    "enemy_moved": round(moved, 1),
                    "enemy_speed": round(e_speed, 1),
                    "valid": not why_bad,
                    "invalid_why": why_bad,
                }
            )
            print(
                f"[시험 조건] 불리 차이 {'-' if diff is None else f'{diff:+.2f}'}초"
                + (f" / 적 출발점에서 {moved:.1f} m, 속도 {e_speed:.1f}" if MOVING else "")
                + (" -> 조건 맞음" if not why_bad else " -> 조건 안 맞음: " + ", ".join(why_bad))
            )
            return (
                _cp_start(pos, t, now) if CP_MODE else _decide(pos, t, now)
            )  # 발견 틱에 바로 판단
        cmd, done = _follow(pos, 3.0)
        if done:
            _finish(False, pos, t, "적을 못 만나고 목적지 도착 (배치 확인 필요)")
        return cmd

    if CP_MODE and ph in ("교전", "도착"):
        r = _cp_step(pos, t, now)
        if r is not None:
            return r
        ph = S["phase"]

    if ph == "교전":
        if MOVING:  # 적이 멈춘 자리가 바뀌었거나 우리가 많이 움직였으면 다시 준비
            ep, e = _enemy_xz(), S["enemy"] or {}
            if (
                ep
                and (e.get("speed") or 0.0) < 0.3
                and math.dist(ep, S["duel"].enemy_pos) > REBUILD_SLIDE
            ):
                _build_duel(pos, f"적이 멈춘 자리 {math.dist(ep, S['duel'].enemy_pos):.1f} m 바뀜")
            elif math.dist(pos, S["duel_center"]) > REBUILD_MOVE:
                _build_duel(pos, "우리가 창 가운데서 멀어짐")
        n_shot = len((S["enemy"] or {}).get("shots") or [])
        if n_shot:  # 숨기 전에 적이 쏨 = M3 실패 (더 볼 필요 없음)
            _finish(False, pos, t, f"숨기 전에 적이 {n_shot}발 쏨")
            return _cmd("STOP")
        plan = S["plan"].plan if S["plan"] is not None else None
        if (
            plan is not None and plan.kind == "hold" and S["speed"] < STOPPED
        ):  # 제자리 정지로 멈춤 -> 성적표
            S["phase"] = "도착"
            return _step(pos, t, now, vis)
        if plan is not None and duel.hide_stop_now(
            _tank_state(pos), plan, S["duel"].vf
        ):  # 미리 브레이크
            S["phase"] = "도착"
            print(
                f"[브레이크] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) 속도 {S['speed']:.1f} / 멈출 자리가 숨는 곳 -> STOP"
            )
            return _cmd("STOP")
        return _decide(pos, t, now)

    if ph == "도착":
        if S["speed"] >= STOPPED:
            return _cmd("STOP")
        hid = _hidden3(pos)
        n_shot = len((S["enemy"] or {}).get("shots") or [])
        held = S["plan"] is not None and S["plan"].plan.kind == "hold"
        if (
            not hid and n_shot == 0 and not held
        ):  # 지나쳐서 멈춤 -> 다시 판단 (36-6은 여기서 실패로 끝냈음)
            print(f"[지나침] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) 멈춘 자리가 보임 -> 다시 판단")
            S["phase"], S["plan"] = "교전", None
            return _decide(pos, t, now)
        if hid and S["t_safe"] is None:
            S["t_safe"] = t
            print(
                f"[완전 은폐] {t:.1f}초 ({pos[0]:.1f}, {pos[1]:.1f}) / 발견 후 {t - S['t_detect']:.1f}초 (멈춘 자리 폭 전체 가려짐)"
            )
        ok = hid and n_shot == 0
        why = (
            "적이 쏘기 전에 숨음 (발사 0발, 폭 전체 안 보임)"
            if ok
            else f"숨긴 했지만 그 전에 적이 {n_shot}발 쏨"
            if n_shot
            else "중심만 숨음: 폭 전체가 숨는 자리로 안 보이게 갈 길이 없어 제자리 정지"
            if held and not vis
            else "멈춘 자리가 적에게 보임"
        )
        _finish(ok, pos, t, why)
        return _cmd("STOP")
    return _cmd("STOP")


def _watch_shots(t):
    e = S["enemy"] or {}
    shots = e.get("shots") or []
    for sh in shots[S["shots_seen"] :]:
        print(
            f"[적 발사!] {t:.1f}초 / 적이 우리를 본 뒤 {sh['t_after_seen']}초 / 그때 우리 {sh['blue_pos']} "
            f"({'숨기 전' if S['t_hidden'] is None else '숨은 뒤(다시 보임)'})"
        )
    S["shots_seen"] = len(shots)
    if e.get("t_aimed") and e.get("t_seen") and not S["aimed_seen"]:
        S["aimed_seen"] = True
        print(f"[적 조준 완료] {t:.1f}초 / 적이 우리를 본 뒤 {e['t_aimed'] - e['t_seen']:.1f}초")


@app.route("/info", methods=["POST"])
def info():
    return jsonify({"status": "success", "control": ""})


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})


@app.route("/state", methods=["GET"])
def state():
    """우리 정답지 (적 서버가 읽음): 위치·높이·적에게 보이는지(장애물 + 지형)·단계"""
    p = S["pos"]
    return jsonify(
        {
            "phase": S["phase"],
            "x": p and p[0],
            "y": S["y"],
            "z": p and p[1],
            "visible": S["vis"],
            "turret_yaw": S["turret"],
            "t": time.time(),
        }
    )


@app.route("/collision", methods=["POST"])
def collision():
    print(f"[충돌!] {request.get_json(force=True, silent=True)}")
    return jsonify({"status": "success"})


@app.route("/update_bullet", methods=["POST"])
@app.route("/set_destination", methods=["POST"])
@app.route("/detect", methods=["POST"])
@app.route("/stereo_image", methods=["POST"])
def ignore():
    return jsonify({"status": "success"})


if __name__ == "__main__":
    print(f"[M3 시뮬레이터 시험] 배치 {PLACE}: {CFG['memo']}")
    print(f"  우리 {BLUE_START[0::2]} -> {GOAL} / 적 {RED_START[0::2]} / 포트 5000")
    print(f"  적 서버 실행: python -m experiments.planning.tools.enemy_turret {ENEMY_ARGS}")
    print("  순서: 적 서버 먼저 -> 이 서버 -> 시뮬레이터 Versus, Load Map(near_map.map) -> Start")
    get_terrain()  # 지형 미리 읽기
    if CP_MODE:
        # Ctrl+C 는 계산 process 에도 같이 감 -> 거기서는 무시 (서버가 끝나면 같이 끝남, 안 그러면 Traceback 이 찍힘)
        POOL = ProcessPoolExecutor(
            max_workers=2, initializer=signal.signal, initargs=(signal.SIGINT, signal.SIG_IGN)
        )
    app.run(host="0.0.0.0", port=5000)
