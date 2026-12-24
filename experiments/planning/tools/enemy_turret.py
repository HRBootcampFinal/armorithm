# ============================================================
# 셀23-15: experiments/planning/tools/enemy_turret.py  (적 전차 서버: 자리 잡기 -> 포신 준비 -> (달리기) -> 우리가 보이면 멈춰서 조준·발사, 지형 반영)
#  - 왜 필요한가
#      M3 다시 정리: "적이 쏘기 전에 숨으면 성공, 맞으면 실패"
#      -> 지금까지 적은 서 있기만 했음 -> 적도 우리를 보면 '반응 -> 포신 회전 -> 조준되면 발사' 하게 만듦
#      -> 우리 쪽 판단(T적 vs T우리)이 맞았는지 시뮬레이터 안에서 '실제로 쐈는지 / 맞았는지'로 확인
#  - 23-6에서 바뀐 점
#      a) 실행할 때 적 위치와 처음 포신 위아래 각도도 받음 (배치 C처럼 적 위치를 바꿔 시험)
#           python -m experiments.planning.tools.enemy_turret 230              (좌우 230°, 위치 (180,75), 위아래 0°)
#           python -m experiments.planning.tools.enemy_turret 230 200 90       (위치 (200,90))
#           python -m experiments.planning.tools.enemy_turret 230 200 90 8     (처음 포신을 위로 8° 들고 대기)
#      b) 위아래 포신(R/F)도 처음 각도로 맞춤 (셀37 실측: 한계 -5° ~ +10°, 올림 약 6°/s, 내림 약 3.5°/s)
#      c) 우리가 보이면 교전: 반응(REACT) -> 조준(좌우 + 위아래 동시에) -> 조준 오차 안이면 발사 -> 재장전 대기
#         - '보이는지'와 우리 위치·높이는 우리 M3 서버 http://127.0.0.1:5000/state 에서 읽음
#           (적 서버엔 장애물 정보가 없어서, 시야 계산은 한곳(우리 서버)에서만 함)
#         - 우리 서버에 /state가 아직 없으면(셀36-4) 교전 없이 지금처럼 서 있기만 함
#      d) 새 판 시작을 알아채고 처음부터: 위치가 확 바뀜 / 대기 중 포신이 목표에서 벗어남(시뮬레이터가 180°로 되돌림)
#         / 우리 서버가 '대기' 단계로 돌아감
#      e) /state에 발사 기록(시각, 그때 우리 위치, 보였는지)과 교전 단계 추가 -> 우리 서버가 성적표에 씀
#  - 23-7에서 바뀐 점 (셀36-5 시험: 적 포신이 0.8~1.1°에서 더 안 내려가 한 발도 못 쏨)
#      f) 위아래 목표를 지형(DEM, 셀38)으로 계산: 적 포신 높이(땅 + 2.0) -> 우리 몸통(땅 + 1.2)
#         (23-7은 두 전차의 y 차이만 썼음 -> 이제 우리 서버 y가 없어도 계산됨)
#      g) 위아래 한계도 지형으로: 그 방향 차체 들림만큼 한계가 올라감/내려감 (셀38 pitch_limits)
#         -> 23-7은 늘 -5 ~ +10이라고 보고 끝까지 내리려다 멈춤 / 이제는 실제 한계까지만
#         -> 시험 배치는 '적이 겨눌 수 있는 자리'만 쓰기로 함 (한계 밖이면 쏘지 않고 '조준 불가'만 기록)
#      h) 발사 오차: 위아래 0.5° -> 1.5° (77 m에서 약 2 m = 전차 높이 안, 맞았는지는 시뮬레이터가 판정)
#      i) 좌우 조준 완료 시각(t_yaw_aimed)도 따로 기록 -> 우리 숨은 시각과 비교하기 쉽게
#      - 위아래 각도 turret.y 는 '땅 기준(실제) 각도' (셀36-5: 좌우로 돌 때 기울어진 차체 때문에 값이 같이 변함)
#  - 23-9에서 바뀐 점 (M3 P4: 적도 달리다가 마주침)
#      j) 실행 인자 5·6번째 = 달려갈 목표 (x z). 주면 '달리는 적', 안 주면 지금처럼 '서 있는 적'
#           python -m experiments.planning.tools.enemy_turret 90 180 100 0 280 100   (자리 (180,100) -> 동쪽 (280,100)로 달림, M3 P4)
#      k) 달리는 적의 순서: 차체를 달릴 방향으로 돌림(차체) -> 포신을 달리는 방향으로(포신) -> 준비 끝
#         -> 우리 서버가 '주행'을 시작하면 같이 출발(주행) -> 우리가 보이면 그 자리에서 STOP(정지 사격) -> 반응 -> 조준 -> 발사
#         (포신은 달리는 동안 계속 달리는 방향 = 미리 조준 아님 / 서로 보이는 순간부터 조준)
#      l) /state에 차체 속도(speed)와 달리는 중인지(moving) 추가 -> 우리 서버가 '적이 멈췄나'를 보고 결투 준비를 다시 함
#  - 23-10에서 바뀐 점 (P4 실제 시험: 적이 동쪽(90°)이 아니라 약 150° 쪽으로 1.6 m 가다 멈춤 = 사실상 서 있는 적)
#      m) 원인: 차체 방향을 '명령 x 시간'으로만 셈 (회전 세기 weight를 무시) -> 22초 동안 왔다갔다, 끝나고도 약 60° 틀림
#         -> 고침: 포탑은 차체에 붙어 돌기 때문에, 차체를 돌리는 동안(포탑 명령 없음) '포탑 좌우 각도 = 차체 방향 + 고정 차이'
#            -> 시뮬레이터가 주는 포탑 각도로 차체 방향을 '잼' (실측: 차체만 돌렸는데 포탑 180° -> 70° -> 134°로 같이 움직임)
#      n) 명령으로 셀 때도 회전 세기(weight)를 곱함 (주행 중 방향 고칠 때)
#      o) 새 판이면 달리는 적은 처음(차체 돌리기)부터 다시 (시뮬레이터가 차체도 남쪽으로 되돌림)
#  - 23-11에서 바뀐 점 (36-11 P2 2회차: 우리가 7.8초 보였는데 한 발도 못 쏨 = 적이 실제보다 약했음)
#      p) 끝 조준이 1.1~1.3°에서 멈춤 (P4 때도 -1.2°): 오차가 작으면 세기 0.1(= 한 틱 2.2°)을 보내는데
#         시뮬레이터가 그만큼 안 돌림 (아주 작은 세기는 무시하는 듯) -> 허용 ±1.0° 안으로 영영 못 들어감
#         -> 고침 1: 지난 틱에 보낸 세기만큼 실제로 돌았는지 봄 -> 기대의 30%도 안 돌았으면
#            '먹히는 가장 작은 세기'(w_min)를 그 1.5배로 올려 기억 (좌우·위아래 따로)
#         -> 고침 2: 남은 오차가 w_min으로 도는 양보다 작으면 (그대로 보내면 넘어가거나 안 돎)
#            한 틱 '반대쪽으로 w_min만큼 물러났다가' 다음 틱에 정확한 세기로 돌아옴 (두 틱, 약 1.1초)
#            오차가 허용의 60% 안이면 그대로 둠
#         (세기를 그냥 키우기만 하면 샌드박스에서 ±2° 사이를 왔다갔다 하며 오히려 늦어짐 -> 그래서 물러났다 돌아오기)
#      q) 달리는 우리를 쫓을 때 2~7° 뒤처짐: 지금 위치를 겨누면, 명령이 도는 한 틱 동안 우리가 또 움직임
#         -> 고침: 돌리는 목표는 '한 틱 뒤 우리 위치'(우리 위치 변화로 속도를 재서 앞으로 0.55초)
#            발사 판정은 그대로 '지금 우리 위치' 기준 오차 (쏘는 순간의 포신 방향이 맞아야 하니까)
#         -> 적이 더 잘 쏘게 되는 쪽이라 우리 시험은 더 엄격해짐
#  - 23-12에서 바뀐 점 (23-11 실제 시험 2번: 포신 준비에서 위아래가 9°대에 13~30초 멈춤 -> 우리 서버도 계속 대기)
#      r) 원인 (샌드박스 재현): 좌우로 돌 때 위아래 값도 같이 변함 (기울어진 차체, 셀36-5)
#         -> 23-11이 그걸 '위아래가 안 돎'으로 잘못 배워 w_min을 1.0까지 올림
#         -> 남은 오차가 1.9° 안쪽이 되면 '물러나기(위로 3.3°)'와 '내리기(1.9°)'를 번갈아 하며 제자리 맴돎
#            (출력이 약 2틱마다라 늘 같은 쪽만 찍혀 9°에 멈춘 것처럼 보였음)
#         -> 고침 1: 위아래는 '지난 틱에 좌우 명령이 없었을 때만' 배움 (좌우 회전이 섞인 값으로 배우지 않음)
#         -> 고침 2: w_min 최대 0.4 (배운 값이 틀려도 물러나는 양이 작게)
#         -> 고침 3: 물러난 바로 다음 틱엔 다시 물러나지 않음 (번갈아 맴돌기 방지)
#         -> 고침 4: 처음 포신 준비(포신 단계)와 달리는 동안 포신 유지는 배우기·물러나기 없이 23-10 방식 그대로
#            (정밀할 필요 없음, 23-10은 포신 준비가 1초 안에 끝났음)
#  - 23-13에서 바뀐 점 (23-12 실제 시험: 위아래가 8.5°대에서 55초 동안 안 내려감 + 그 뒤 '새 판 감지'가 끝없이 반복)
#      s) 위아래가 안 내려간 것: 23-10과 똑같은 명령(아래로 세기 1.0)인데도 안 움직임
#         -> 지형(DEM)으로 계산한 한계(+4.7°)보다 실제 차체가 더 들려 있어서 실제 한계가 약 8.5°였던 것으로 봄
#            (시뮬레이터 안 차체 자세는 DEM 계산과 몇 도 다를 수 있음)
#         -> 고침: 포신 준비 중 '세기 1.0으로 보내는데 4틱(약 2.2초) 동안 0.3°도 안 움직이면' 실제 한계에 걸린 것으로 보고
#            지금 각도로 준비 끝 (좌우가 맞았을 때만) + '한계에 걸림' 출력
#      t) 새 판 감지 반복: 대기 중 확인을 '처음 목표 0°'와 비교했음 -> 실제 준비 각도 5.2°와 차이 5.2 > 5 -> 매 틱 '새 판'
#         (23-10에서도 있던 문제, 그동안은 준비 각도가 4.3~4.7°라 우연히 안 걸렸음)
#         -> 고침: 대기 중 확인은 '준비 끝났을 때의 실제 각도'와 비교
#  - 23-14에서 바뀐 점 (M3 P2 실제 시험: T적 2.75초로 배치를 맞췄는데 실제 4.3초 -> 불리 차이 -0.97초로 무효)
#      u) 원인: 시뮬레이터가 새 판으로 포신을 180°로 되돌린 틱에, '새 판 감지'(phase 변경)보다 먼저
#         포신 값이 갱신됨 -> 그 사이 우리 서버가 /state를 읽으면 ready=True + 포신 180° -> 180°로 배치를 맞춤
#         -> 고침: /state의 ready는 phase가 '준비 끝'이어도 포신이 ready_yaw / ready_pitch에서
#            DRIFT_TOL보다 벗어나 있으면 False (_ready_flag, 새 판 감지와 같은 기준)
#  - 23-15에서 바뀐 점 (23-14 뒤 코드 점검에서 발견, 모의로 재현)
#      v) 원인: 앞 판이 '조준'·'재장전'으로 끝난 채 Restart하면, 새 판 감지 직전의 /state가 ready=True + 포신 180°
#         (23-14의 포신 확인은 '준비 끝'일 때만 걸림 -> 적이 우리를 본 판 다음에는 같은 무효가 또 날 수 있음)
#         -> 고침: ready는 '준비 끝' + 포신이 그대로일 때만 True (주행·반응·조준·재장전 = False)
#            우리 서버는 ready를 대기 단계에서만 읽음 -> 교전 중 동작에는 영향 없음
#  - 임시 값 (바꿔도 됨)
#      REACT 0.5초 (보이고 나서 알아채는 시간) / 발사 조건: 좌우 ±1°, 위아래 ±1.5° 안 + 보일 때
#      RELOAD 6초 (재장전, 실제 값 모름) / 탄도 보정 0° (거리별로 더 들어야 하는 각도, 사격팀에 확인 필요)
#  - 위아래 각도: 셀37 실측 turret.y (R = 값이 커짐 = 위로 든다고 봄)
#      -> 적이 쏜 포탄이 땅에 박히면 이 방향이 반대인 것 -> PITCH_SIGN을 -1로
#  - 정답지 확인: 브라우저에서 http://127.0.0.1:5100/state
# ============================================================
import json
import logging
import math
import sys
import time
import urllib.request

from flask import Flask, jsonify, request

from tank_autonomy.decide.planning.common.terrain import get_terrain

# ---------------- 실행 인자 ----------------
TARGET = (
    float(sys.argv[1]) if len(sys.argv) > 1 else 230.0
)  # 처음 포신 좌우 각도 (0° = 북쪽, 시계방향)
SPOT = (
    (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (180.0, 75.0)
)  # 적 자리 (x, z)
TARGET_PITCH = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0  # 처음 포신 위아래 각도
DRIVE_GOAL = (
    (float(sys.argv[5]), float(sys.argv[6])) if len(sys.argv) > 6 else None
)  # 달려갈 목표 (없으면 서 있는 적)
DRIVE_HEADING = (
    None
    if DRIVE_GOAL is None
    else math.degrees(math.atan2(DRIVE_GOAL[0] - SPOT[0], DRIVE_GOAL[1] - SPOT[1])) % 360
)  # 달리는 방향 (차체)

PORT = 5100
BLUE_STATE_URL = "http://127.0.0.1:5000/state"  # 우리 M3 서버의 정답지 (위치·높이·보이는지)
# 경로점: 기본 자리 (180,75)일 때만 바위 줄 G를 피해 동쪽으로 돌아감, 그 밖엔 바로 감 (보통은 이미 자리에 있음)
WAYPOINTS = [(165.0, 282.0), SPOT] if SPOT == (180.0, 75.0) else [SPOT]

# ---------------- 운전 (23-6 그대로) ----------------
START_HEADING = 180.0  # 적은 남쪽을 보고 시작 (실측)
TURN_RATE = 40.0  # 제자리 회전 °/s
TURN_DEG = 12.0  # 방향 차이가 이보다 크면 멈춰서 회전
WP_REACH = 3.0
GOAL_REACH = 2.0
TICK = 0.55
BRAKE_DECEL = 40.0

# ---------------- 포탑 (셀37 실측) ----------------
YAW_PER_TICK = 40.0 * TICK  # 좌우 한 틱 최대 22°
PITCH_UP_PER_TICK = 6.0 * TICK  # 위로 한 틱 최대 약 3.3°
PITCH_DOWN_PER_TICK = 3.5 * TICK  # 아래로 한 틱 최대 약 1.9°
PITCH_MIN, PITCH_MAX = -5.0, 10.0  # 위아래 한계
PITCH_SIGN = 1.0  # R(위로) = turret.y 증가 라고 봄. 반대면 -1
MIN_WEIGHT = 0.1
STALL_RATIO = 0.3  # 지난 틱에 기대한 회전의 이만큼도 안 돌았으면 '안 돎' (23-11)
WMIN_UP = 1.5  # 안 돌았으면 '먹히는 가장 작은 세기'를 이만큼 올림
WMIN_MAX = 0.4  # 배운 w_min 최대 (23-12: 잘못 배워도 물러나는 양이 작게)
SETTLE = 0.6  # 오차가 허용 범위의 이 비율 안이면 더 안 돌림 (물러났다 돌아오기 안 함)
LEAD_SEC = TICK  # 움직이는 우리를 겨눌 때 앞으로 내다보는 시간 (한 틱, 23-11)
READY_YAW_TOL = 1.5  # 처음 포신 맞추기 오차
READY_PITCH_TOL = 0.5
DRIFT_TOL = 5.0  # 대기 중 포신이 목표에서 이만큼 벗어나면 '새 판'으로 봄
HULL_TOL = 3.0  # 달리는 적: 차체를 달릴 방향으로 이만큼까지 맞춤
READY_STALL_TICKS = (
    4  # 포신 준비: 세기 1.0인데 이 틱 수 동안 위아래가 안 움직이면 '실제 한계에 걸림' (23-13)
)
READY_STALL_DEG = 0.3  #   '안 움직임' 기준 (°)

# ---------------- 교전 (임시 값) ----------------
REACT = 0.5  # 보이고 나서 반응하기까지 (초)
FIRE_YAW_TOL = 1.0  # 좌우 조준 오차 (100m에서 약 1.7m)
FIRE_PITCH_TOL = 1.5  # 위아래 조준 오차 (23-8: 0.5 -> 1.5)
RELOAD = 6.0  # 쏜 뒤 다음 발사까지 (초, 실제 값 모름)
BALLISTIC = 0.0  # 탄도 보정 (거리별 추가 각도, 사격팀 값 받으면 _ballistic()에 넣기)

app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.ERROR)  # "POST ... 200" 줄 숨김


def _fresh():
    return {
        "phase": "이동",
        "wp": 0,
        "heading": START_HEADING,
        "prev_pos": None,
        "prev_t": None,
        "speed": 0.0,
        "last_cmd": "",
        "pos": None,
        "y": None,
        "turret": None,
        "pitch": None,
        "t0": time.time(),
        "last_print": 0.0,
        "arrived_at": None,
        "t_seen": None,
        "t_aimed": None,
        "t_yaw_aimed": None,
        "t_last_fire": None,
        "shots": [],
        "bullets": [],
        "aim": None,
        "blue": None,
        "blue_ok": None,
        "drove": False,
        "ad_w": 0.0,
        "hull_off": None,
        "wmin_y": MIN_WEIGHT,
        "wmin_p": MIN_WEIGHT,
        "w_y": 0.0,
        "w_p": 0.0,
        "bo_y": False,
        "bo_p": False,
        "prev_tur": None,
        "prev_pit": None,
        "exp_y": 0.0,
        "exp_p": 0.0,
        "blue_prev": None,
        "blue_v": (0.0, 0.0),
        "ready_yaw": TARGET,
        "ready_pitch": TARGET_PITCH,
        "rp_prev": None,
        "rp_stall": 0,
    }


st = _fresh()


# ---------------- 도우미 ----------------
def _adiff(a, b):
    """a - b 를 -180~180 으로"""
    return (a - b + 180) % 360 - 180


def _bearing(a, b):
    """a -> b 방향 (0° = +z, 시계방향)"""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def _ballistic(dist):
    """탄도 보정 각도 (지금은 0, 사격팀에게 '거리별로 몇 도 더 드는지' 받으면 여기에)"""
    return BALLISTIC


def blue_state():
    """우리 M3 서버 정답지 (없거나 꺼져 있으면 None)"""
    try:
        with urllib.request.urlopen(BLUE_STATE_URL, timeout=0.2) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:  # noqa: BLE001
        return None


def _reply(ws="STOP", ad="", ad_w=0.0, qe="", qe_w=0.0, rf="", rf_w=0.0, fire=False):
    st["last_cmd"] = ad if ad else ws
    st["ad_w"] = ad_w if ad else 0.0  # 회전 세기 (차체 방향 셀 때 곱함, 23-10)
    if not qe:  # 포신 명령을 안 보냄 -> 다음 틱에 '안 돌았다'고 잘못 배우지 않게 (23-11)
        st["exp_y"] = 0.0
    if not rf:
        st["exp_p"] = 0.0
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": 1.0},
            "moveAD": {"command": ad, "weight": ad_w},
            "turretQE": {"command": qe, "weight": qe_w},
            "turretRF": {"command": rf, "weight": rf_w},
            "fire": fire,
        }
    )


def _axis(err, per_tick, deadband, settle, k, backoff=True):
    """
    한 축(좌우 'y' / 위아래 'p') 명령 정하기 (23-11) -> (방향 부호 +1/-1, 세기)
      - 오차가 작아 허용 안(settle)이면 0
      - 필요한 세기(오차 / 한 틱 최대)가 '먹히는 가장 작은 세기'(w_min) 이상 -> 그대로 (정확히 도착)
      - 그보다 작으면 -> 반대쪽으로 w_min만큼 물러남 (다음 틱엔 오차가 커져서 정확한 세기로 돌아올 수 있음)
        단, 바로 앞 틱에 물러났으면 이번엔 w_min으로 그냥 다가감 (번갈아 맴돌기 방지, 23-12)
      - backoff=False: 물러나지 않고 max(w_min, 필요 세기)로 다가감 (23-10 방식, 처음 포신 준비용)
    """
    toward = 1 if err > 0 else -1
    if abs(err) <= max(deadband, settle):
        st["bo_" + k] = False
        return 0, 0.0
    need = abs(err) / per_tick
    wmin = st["wmin_" + k]
    if need >= wmin or not backoff or st["bo_" + k]:
        st["bo_" + k] = False
        return toward, min(1.0, max(wmin, need))
    st["bo_" + k] = True
    return -toward, wmin


def _learn(k, moved, expected):
    """지난 틱에 보낸 세기로 거의 안 돌았으면 w_min을 올림 (시뮬레이터가 작은 세기를 무시, 23-11, 최대 0.4: 23-12)"""
    if expected > 0.05 and moved < STALL_RATIO * expected:
        st["wmin_" + k] = min(WMIN_MAX, max(st["wmin_" + k], st["w_" + k] * WMIN_UP))


def _turret_cmd(yaw_goal, pitch_goal, adapt=True, settle_y=0.0, settle_p=0.0, backoff=True):
    """
    포신을 (좌우, 위아래) 목표로 돌리는 명령 + 지금 오차
      - 세기 = 오차 / 한 틱 최대 회전 (가까워지면 천천히 -> 넘어가지 않게)
      - 23-11: 작은 세기가 안 먹히면 w_min을 배우고, 그보다 작은 오차는 '물러났다 돌아오기' (_axis)
      - settle_y / settle_p: 이 오차 안이면 더 안 돌림 (발사 허용 범위의 60%)
      - 좌우 E = 시계방향 (23-4 실측), 위아래 R = 위로 (PITCH_SIGN)
      - adapt=False: 배우지 않음 (달리는 중엔 차체가 돌면 포신도 같이 돌아서 '실제 회전'을 믿을 수 없음)
      - backoff=False: 물러났다 돌아오기 안 함 (처음 포신 준비, 23-12)
    """
    ey = _adiff(yaw_goal, st["turret"])
    ep = (pitch_goal - st["pitch"]) * PITCH_SIGN
    if adapt and st["prev_tur"] is not None:
        _learn("y", abs(_adiff(st["turret"], st["prev_tur"])), st["exp_y"])
        if st["exp_y"] == 0.0:  # 위아래는 지난 틱에 좌우를 안 돌렸을 때만 배움 (23-12)
            _learn("p", abs(st["pitch"] - st["prev_pit"]), st["exp_p"])
    sy, qe_w = _axis(ey, YAW_PER_TICK, 0.3, settle_y, "y", backoff)
    qe = "E" if sy > 0 else "Q"
    per = PITCH_UP_PER_TICK if ep > 0 else PITCH_DOWN_PER_TICK
    sp, rf_w = _axis(ep, per, 0.2, settle_p, "p", backoff)
    if sp != (1 if ep > 0 else -1) and rf_w:  # 물러나는 방향이 반대면 그 방향 속도로
        per = PITCH_DOWN_PER_TICK if ep > 0 else PITCH_UP_PER_TICK
    rf = "R" if sp > 0 else "F"
    st["prev_tur"], st["prev_pit"] = st["turret"], st["pitch"]
    st["w_y"], st["w_p"] = qe_w, rf_w
    st["exp_y"] = qe_w * YAW_PER_TICK if adapt else 0.0  # 다음 틱에 '얼마나 돌았나' 비교할 기대값
    st["exp_p"] = rf_w * per if adapt else 0.0
    return (qe if qe_w else "", qe_w, rf if rf_w else "", rf_w), ey, ep


def _track_blue(p, now):
    """
    우리 전차 속도 재기 (23-11): 우리 서버 위치는 우리 틱마다만 바뀜 -> '바뀐 순간'끼리 비교
      한동안(1.2초) 안 바뀌면 멈춘 것으로 봄
    """
    bp = st["blue_prev"]
    if bp is None:
        st["blue_prev"] = (p, now)
        return
    d, dt = math.dist(p, bp[0]), now - bp[1]
    if d > 0.05:
        if 0.1 < dt < 2.0 and d < 30.0:
            st["blue_v"] = ((p[0] - bp[0][0]) / dt, (p[1] - bp[0][1]) / dt)
        st["blue_prev"] = (p, now)
    elif dt > 1.2:
        st["blue_v"] = (0.0, 0.0)
        st["blue_prev"] = (p, now)


def _update_state(pos, now):
    """위치·속도·차체 방향 갱신 (23-6 그대로)"""
    if st["prev_pos"] is not None:
        dt = max(now - st["prev_t"], 1e-3)
        step = math.dist(pos, st["prev_pos"])
        if step > 20:  # 위치가 확 바뀜 = 새 판 시작 -> 처음부터
            print("[적 서버] 새 판 감지 (위치 변화) -> 처음부터 다시")
            st.update(_fresh())
            return
        st["speed"] = step / dt
        if st["phase"] == "차체" and st["hull_off"] is not None and st["turret"] is not None:
            pass  # 차체 돌리는 중: 아래 get_action에서 포탑 각도로 잼 (23-10)
        elif st["last_cmd"] == "D":
            st["heading"] = (
                st["heading"] + TURN_RATE * st["ad_w"] * dt
            ) % 360  # 회전 세기 곱함 (23-10)
        elif st["last_cmd"] == "A":
            st["heading"] = (st["heading"] - TURN_RATE * st["ad_w"] * dt) % 360
        elif step > 0.5:
            st["heading"] = _bearing(st["prev_pos"], pos)
    st["prev_pos"], st["prev_t"] = pos, now


def _drifted(tur, pit):
    """포신이 '준비 끝' 때 실제 각도에서 DRIFT_TOL보다 벗어났나 (새 판 감지와 /state ready가 같이 씀, 23-14)"""
    return abs(_adiff(st["ready_yaw"], tur)) > DRIFT_TOL or abs(st["ready_pitch"] - pit) > DRIFT_TOL


def _ready_flag():
    """
    /state의 ready = 우리 서버가 배치를 맞춰도 되나
      '준비 끝'일 때만 (앞 판의 조준·재장전이 남아 있으면 False, 23-15)
      '준비 끝'이라도 포신이 벗어나 있으면(새 판 감지 직전) False (23-14)
    """
    return (
        st["phase"] == "준비 끝"
        and st["turret"] is not None
        and st["pitch"] is not None
        and not _drifted(st["turret"], st["pitch"])
    )


def _reset_engage(why):
    """교전 기록을 지우고 '포신' 단계로 (새 판) / 달리는 적은 차체 돌리기부터 (시뮬레이터가 차체도 되돌림, 23-10)"""
    if DRIVE_GOAL:
        print(f"[적 서버] 새 판 감지 ({why}) -> 달리는 적: 차체 돌리기부터 다시")
        st.update(_fresh())
        return
    print(f"[적 서버] 새 판 감지 ({why}) -> 포신부터 다시")
    st.update(
        phase="포신",
        t_seen=None,
        t_aimed=None,
        t_yaw_aimed=None,
        t_last_fire=None,
        shots=[],
        bullets=[],
        aim=None,
        blue_prev=None,
        blue_v=(0.0, 0.0),
        prev_tur=None,
        prev_pit=None,
        exp_y=0.0,
        exp_p=0.0,
        wmin_y=MIN_WEIGHT,
        wmin_p=MIN_WEIGHT,
        bo_y=False,
        bo_p=False,
        ready_yaw=TARGET,
        ready_pitch=TARGET_PITCH,
        rp_prev=None,
        rp_stall=0,
    )


# ---------------- 시뮬레이터 주소 ----------------
@app.route("/get_action", methods=["POST"])
def get_action():
    d = request.get_json(force=True, silent=True) or {}
    now = time.time()
    try:
        pos = (float(d["position"]["x"]), float(d["position"]["z"]))
        tur = float(d["turret"]["x"]) % 360
        pit = float(d["turret"].get("y", 0.0))
    except (KeyError, TypeError, ValueError, AttributeError):
        return _reply()
    _update_state(pos, now)
    st["pos"], st["turret"], st["pitch"] = pos, tur, pit
    try:
        st["y"] = float(d["position"].get("y"))
    except (TypeError, ValueError):
        st["y"] = None

    if (
        st["phase"] == "이동"
        and math.dist(pos, WAYPOINTS[-1]) <= GOAL_REACH + 1.0
        and st["speed"] < 0.3
    ):
        st["phase"] = (
            "차체" if DRIVE_GOAL else "포신"
        )  # 이미 자리에 있음 -> 운전 생략 (달리는 적은 차체부터 돌림)
        print(
            f"[적 서버] 이미 자리에 있음: ({pos[0]:.1f}, {pos[1]:.1f}) -> "
            + (f"차체를 달릴 방향 {DRIVE_HEADING:.0f}°로 -> " if DRIVE_GOAL else "")
            + f"포신 좌우 {TARGET:.0f}° / 위아래 {TARGET_PITCH:.1f}°"
        )

    if st["phase"] in ("준비 끝", "주행", "반응", "조준", "재장전"):
        b = blue_state()
        st["blue_ok"] = b is not None
        st["blue"] = b
        if b and b.get("phase") == "대기" and st["phase"] != "준비 끝":
            _reset_engage("우리 서버가 대기 단계")
        elif st["phase"] == "준비 끝" and _drifted(tur, pit):  # 준비 끝 때 실제 각도와 비교 (23-13)
            _reset_engage(f"대기 중 포신이 {tur:.0f}° / {pit:.1f}°로 바뀜")

    if st["phase"] == "차체":  # 차체 방향 = 포탑 각도 - 고정 차이 (포탑은 차체에 붙어 돎, 23-10)
        if st["hull_off"] is None:
            if (
                abs(_adiff(tur, START_HEADING)) > 5.0
            ):  # 새 판 직후엔 포탑도 남쪽(180°) -> 아직 아니면 되돌려질 때까지 기다림
                return _reply("STOP")  #  (이 틱엔 아무 명령도 안 함)
            st["hull_off"] = _adiff(
                tur, START_HEADING
            )  # 시작: 차체 남쪽(180°)일 때 포탑 각도와의 차이 (실측 0°)
        st["heading"] = (tur - st["hull_off"]) % 360
    if st["phase"] == "이동":
        cmd = _drive(pos)
    elif st["phase"] == "차체":
        cmd = _hull()
    elif st["phase"] == "포신":
        cmd = _ready()
    else:
        cmd = _engage(now)

    if now - st["last_print"] >= 1.0:
        st["last_print"] = now
        aim = st["aim"]
        aim_s = "" if not aim else f" / 조준 오차 좌우 {aim['ey']:+.1f}° 위아래 {aim['ep']:+.1f}°"
        if aim and max(aim["wmin"]) > MIN_WEIGHT:
            aim_s += f" / 먹히는 최소 세기 좌우 {aim['wmin'][0]:.2f} 위아래 {aim['wmin'][1]:.2f}"
        blue_s = {None: "", True: "", False: " / 우리 서버 /state 없음 (교전 안 함)"}[st["blue_ok"]]
        print(
            f"[적 서버 {now - st['t0']:5.1f}초] {st['phase']} / 위치 ({pos[0]:.1f}, {pos[1]:.1f}) / "
            f"포신 좌우 {tur:.1f}° 위아래 {pit:.1f}° / 발사 {len(st['shots'])}발{aim_s}{blue_s}"
        )
    return cmd


def _drive(pos):
    """경로점 따라가기 (23-6 그대로)"""
    goal = WAYPOINTS[st["wp"]]
    last = st["wp"] == len(WAYPOINTS) - 1
    dist = math.dist(pos, goal)
    reach = GOAL_REACH if last else WP_REACH
    if dist <= reach:
        if last:
            if st["speed"] < 0.3:
                st["phase"] = "포신"
                st["arrived_at"] = pos
                print(f"[적 서버] 자리 도착: ({pos[0]:.1f}, {pos[1]:.1f}) -> 포신 준비")
            return _reply("STOP")
        st["wp"] += 1
        goal = WAYPOINTS[st["wp"]]
        dist = math.dist(pos, goal)
    err = _adiff(_bearing(pos, goal), st["heading"])
    if abs(err) > TURN_DEG:
        if st["speed"] > 1.0:
            return _reply("STOP")
        return _reply("STOP", "D" if err > 0 else "A", 1.0)
    v = st["speed"]
    if last and dist <= v * TICK + v * v / (2 * BRAKE_DECEL) + 1.0:
        return _reply("STOP")
    return _reply("W")


def _hull():
    """
    달리는 적: 제자리에서 차체를 달릴 방향으로 돌림 (포신보다 먼저: 차체가 돌면 포신도 같이 돌아서)
      차체 방향은 포탑 각도로 잼 (포탑 명령은 안 보냄 -> 포탑이 차체와 같이 돎, 23-10)
      한 틱 최대 22° -> 남은 각도에 맞춰 세기를 줄여 넘어가지 않게
    """
    err = _adiff(DRIVE_HEADING, st["heading"])
    if abs(err) <= HULL_TOL:
        st["phase"] = "포신"
        print(
            f"[적 서버] 차체 준비 끝: {st['heading']:.1f}° (달릴 방향 {DRIVE_HEADING:.1f}°) -> 포신 맞추기"
        )
        return _reply("STOP")
    return _reply(
        "STOP", "D" if err > 0 else "A", max(0.1, min(1.0, abs(err) / (TURN_RATE * TICK)))
    )


def _drive_route(pos):
    """
    달리는 적: 목표까지 직진 (포신은 계속 달리는 방향 TARGET 유지 = 미리 조준 아님)
      목표에 닿으면 멈추고 '준비 끝'으로 (그 자리에서 서 있는 적처럼 기다림)
    """
    (qe, qe_w, rf, rf_w), _, _ = _turret_cmd(
        TARGET, TARGET_PITCH, adapt=False, backoff=False
    )  # 23-10 방식 (23-12)
    dist = math.dist(pos, DRIVE_GOAL)
    if dist <= GOAL_REACH + 1.0:
        st["phase"], st["drove"] = "준비 끝", True
        print(f"[적 서버] 목표 도착 ({pos[0]:.1f}, {pos[1]:.1f}) -> 우리를 못 만남, 여기서 대기")
        return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)
    err = _adiff(_bearing(pos, DRIVE_GOAL), st["heading"])
    if abs(err) > TURN_DEG:
        if st["speed"] > 1.0:
            return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)
        return _reply("STOP", "D" if err > 0 else "A", 1.0, qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)
    v = st["speed"]
    if dist <= v * TICK + v * v / (2 * BRAKE_DECEL) + 1.0:
        return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)
    return _reply("W", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)


def _ready():
    """처음 포신 맞추기 (좌우 TARGET, 위아래 TARGET_PITCH) -> 준비 끝"""
    lo, hi = get_terrain().pitch_limits(
        st["pos"][0], st["pos"][1], TARGET
    )  # 경사 때문에 못 가는 각도면 한계까지만
    goal_p = min(hi, max(lo, TARGET_PITCH))
    (qe, qe_w, rf, rf_w), ey, ep = _turret_cmd(
        TARGET, goal_p, adapt=False, backoff=False
    )  # 23-10 방식 (23-12)
    # 위아래 '실제 한계' 확인 (23-13): 세기 1.0으로 보내는데 안 움직이는 틱 수 세기
    if (
        st["rp_prev"] is not None
        and rf_w >= 0.99
        and abs(st["pitch"] - st["rp_prev"]) < READY_STALL_DEG
    ):
        st["rp_stall"] += 1
    else:
        st["rp_stall"] = 0
    st["rp_prev"] = st["pitch"]
    stuck = st["rp_stall"] >= READY_STALL_TICKS and abs(ey) <= READY_YAW_TOL
    if (abs(ey) <= READY_YAW_TOL and abs(ep) <= READY_PITCH_TOL) or stuck:
        st["phase"] = "준비 끝"
        st["ready_yaw"], st["ready_pitch"] = (
            st["turret"],
            st["pitch"],
        )  # 대기 중 '새 판' 확인 기준 (23-13)
        if stuck:
            print(
                f"[적 서버] 위아래가 실제 한계에 걸림: 목표 {goal_p:.1f}°인데 {st['pitch']:.1f}°에서 "
                f"{READY_STALL_TICKS}틱 동안 안 움직임 -> 이 각도로 준비 끝 (차체가 DEM 계산보다 더 기울어진 듯)"
            )
        print(
            f"[적 서버] 포신 준비 끝: 좌우 {st['turret']:.1f}° 위아래 {st['pitch']:.1f}° -> 우리가 보일 때까지 대기"
        )
        return _reply("STOP")
    return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)


def _engage(now):
    """
    교전: 준비 끝 -(보임)-> 반응 -(REACT초)-> 조준 -(오차 안 + 보임)-> 발사 -> 재장전 -> 조준 ...
      - 우리가 안 보여도 '마지막으로 본 자리'를 계속 겨눔 (다시 나오면 바로 쏘게)
      - 발사는 '보일 때'만
    """
    b = st["blue"]
    if not b or b.get("x") is None:
        return _reply("STOP")  # 우리 서버 정보 없음 -> 가만히
    vis = bool(b.get("visible"))
    blue = (float(b["x"]), float(b["z"]))
    _track_blue(blue, now)  # 우리 속도 (한 틱 앞을 겨누려고, 23-11)

    if st["phase"] in ("준비 끝", "주행"):
        if not vis:
            if (
                st["phase"] == "준비 끝"
                and DRIVE_GOAL
                and not st["drove"]
                and b.get("phase") == "주행"
            ):
                st["phase"] = "주행"  # 우리 전차가 출발 -> 같이 출발 (23-9)
                print(
                    f"[적 서버] 우리 전차 출발 -> 적도 출발: ({st['pos'][0]:.1f}, {st['pos'][1]:.1f}) -> {DRIVE_GOAL} 방향 {DRIVE_HEADING:.0f}°"
                )
            if st["phase"] == "주행":
                return _drive_route(st["pos"])
            return _reply("STOP")
        moving = st["phase"] == "주행"
        st["phase"] = "반응"
        st["t_seen"] = now
        print(
            f"[적 서버] 우리 전차 발견! ({blue[0]:.1f}, {blue[1]:.1f}) 거리 {math.dist(st['pos'], blue):.1f} -> "
            + ("STOP(정지 사격) + " if moving else "")
            + f"{REACT}초 뒤 조준 시작 / 적 속도 {st['speed']:.1f}"
        )
    if st["phase"] == "반응":
        if now - st["t_seen"] < REACT:
            return _reply("STOP")
        st["phase"] = "조준"

    # 조준 목표: 좌우 = 우리 방향 / 위아래 = 지형으로 계산한 필요 각도 (+ 탄도 보정)
    #   한계 = 차체 기준 -5 ~ +10 + 그 방향 차체 들림 (셀38) -> 한계 밖이면 한계까지만 돌리고 쏘지 않음
    #   돌리는 목표 = 한 틱 뒤 우리 위치 (23-11) / 발사 판정 오차(ey, ep) = 지금 우리 위치 기준
    T = get_terrain()
    vx, vz = st["blue_v"]
    lead = (blue[0] + vx * LEAD_SEC, blue[1] + vz * LEAD_SEC)
    dist = max(math.dist(st["pos"], blue), 1e-3)
    yaw_now = _bearing(st["pos"], blue)
    want_pitch = T.need_pitch(st["pos"], blue) + _ballistic(dist)
    lo, hi = T.pitch_limits(st["pos"][0], st["pos"][1], yaw_now)
    can_reach = lo <= want_pitch <= hi
    yaw_goal = _bearing(st["pos"], lead)
    lo_l, hi_l = T.pitch_limits(st["pos"][0], st["pos"][1], yaw_goal)
    pitch_goal = min(
        hi_l,
        max(
            lo_l, T.need_pitch(st["pos"], lead) + _ballistic(max(math.dist(st["pos"], lead), 1e-3))
        ),
    )
    (qe, qe_w, rf, rf_w), _, _ = _turret_cmd(
        yaw_goal, pitch_goal, settle_y=SETTLE * FIRE_YAW_TOL, settle_p=SETTLE * FIRE_PITCH_TOL
    )
    ey = _adiff(yaw_now, st["turret"])  # 발사 판정용: 지금 우리 위치 기준 오차
    ep = (min(hi, max(lo, want_pitch)) - st["pitch"]) * PITCH_SIGN
    st["aim"] = {
        "yaw_goal": round(yaw_goal, 1),
        "pitch_goal": round(pitch_goal, 2),
        "want_pitch": round(want_pitch, 2),
        "limits": [round(lo, 2), round(hi, 2)],
        "can_reach": can_reach,
        "ey": round(ey, 2),
        "ep": round(ep, 2),
        "dist": round(dist, 1),
        "lead": [round(lead[0], 1), round(lead[1], 1)],
        "blue_v": [round(vx, 1), round(vz, 1)],
        "wmin": [round(st["wmin_y"], 2), round(st["wmin_p"], 2)],
    }
    if abs(ey) <= FIRE_YAW_TOL and st["t_yaw_aimed"] is None:
        st["t_yaw_aimed"] = now
        print(
            f"[적 서버] 좌우 조준 완료: 발견 후 {now - st['t_seen']:.1f}초 (위아래 오차 {ep:+.1f}°)"
        )

    aimed = abs(ey) <= FIRE_YAW_TOL and abs(ep) <= FIRE_PITCH_TOL and can_reach
    if aimed and st["t_aimed"] is None:
        st["t_aimed"] = now
        print(
            f"[적 서버] 조준 완료: 발견 후 {now - st['t_seen']:.1f}초 (좌우 {st['turret']:.1f}° 위아래 {st['pitch']:.1f}°)"
        )
    if not can_reach and now - st["last_print"] >= 1.0:
        print(
            f"[적 서버] 조준 불가: 필요한 위아래 {want_pitch:.1f}°가 이 자리 실제 한계({lo:.1f}~{hi:.1f}°) 밖 (경사 때문)"
        )

    reloading = st["t_last_fire"] is not None and now - st["t_last_fire"] < RELOAD
    st["phase"] = "재장전" if reloading else "조준"
    if aimed and vis and not reloading:
        st["t_last_fire"] = now
        shot = {
            "t_after_seen": round(now - st["t_seen"], 2),
            "blue_pos": [round(blue[0], 1), round(blue[1], 1)],
            "dist": round(dist, 1),
            "yaw": round(st["turret"], 1),
            "pitch": round(st["pitch"], 2),
            "t": now,
        }
        st["shots"].append(shot)
        print(
            f"[적 서버] 발사! #{len(st['shots'])} 발견 후 {shot['t_after_seen']}초 / 우리 위치 {shot['blue_pos']} / 거리 {shot['dist']}"
        )
        return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w, fire=True)
    return _reply("STOP", qe=qe, qe_w=qe_w, rf=rf, rf_w=rf_w)


@app.route("/update_bullet", methods=["POST"])
def update_bullet():
    """포탄 결과 (어떤 내용이 오는지 아직 모름 -> 그대로 기록·출력)"""
    d = request.get_json(force=True, silent=True)
    st["bullets"].append({"t": time.time(), "data": d})
    print(f"[적 서버] 포탄 정보: {d}")
    return jsonify({"status": "success"})


@app.route("/state", methods=["GET"])
def state():
    """정답지: 적 위치·포신·교전 상태 (우리 서버가 읽어 감)"""
    p = st["pos"]
    return jsonify(
        {
            "ready": _ready_flag(),
            "phase": st["phase"],
            "moving": st["phase"] == "주행",
            "speed": st["speed"],
            "drive_goal": DRIVE_GOAL,
            "x": None if p is None else p[0],
            "y": st["y"],
            "z": None if p is None else p[1],
            "turret_yaw": st["turret"],
            "turret_pitch": st["pitch"],
            "body_yaw": st["heading"],
            "target_turret": TARGET,
            "target_pitch": TARGET_PITCH,
            "t_seen": st["t_seen"],
            "t_aimed": st["t_aimed"],
            "t_yaw_aimed": st["t_yaw_aimed"],
            "shots": st["shots"],
            "bullets": st["bullets"][-5:],
            "aim": st["aim"],
            "t": time.time(),
        }
    )


@app.route("/start", methods=["GET"])
def start():
    """일시정지 중 시뮬레이터가 1초마다 물어봄 -> "start"로 답하면 다시 시작 (API 문서)"""
    return jsonify({"control": "start"})


@app.route("/", defaults={"path": ""}, methods=["GET", "POST"])
@app.route("/<path:path>", methods=["GET", "POST"])
def other(path):
    """그 밖의 주소는 받기만 함"""
    return jsonify({"status": "success", "control": ""})


if __name__ == "__main__":
    print(
        f"[적 서버] 포트 {PORT} / 자리 {SPOT} / 처음 포신 좌우 {TARGET:.0f}° 위아래 {TARGET_PITCH:.1f}° (Versus 모드: Red = 이 서버)"
    )
    if DRIVE_GOAL:
        print(
            f"  달리는 적: 우리 전차가 출발하면 {SPOT} -> {DRIVE_GOAL} (방향 {DRIVE_HEADING:.0f}°) / 우리가 보이면 멈춰서 조준"
        )
    T = get_terrain()  # 시작할 때 한 번 읽어 둠 (DEM, 셀38)
    lo, hi = T.pitch_limits(SPOT[0], SPOT[1], TARGET)
    print(
        f"  지형: 자리 높이 {T.height(*SPOT):.2f} m / 처음 포신 방향({TARGET:.0f}°)으로 실제 위아래 한계 {lo:+.1f}° ~ {hi:+.1f}°"
    )
    print(
        f"  교전: 우리가 보이면 {REACT}초 반응 -> 조준(좌우 ±{FIRE_YAW_TOL}°, 위아래 ±{FIRE_PITCH_TOL}°) -> 발사 / 재장전 {RELOAD}초"
    )
    print(
        f"  우리 정답지: {BLUE_STATE_URL} (없으면 교전 안 함) / 적 정답지: http://127.0.0.1:{PORT}/state"
    )
    app.run(host="0.0.0.0", port=PORT)
