# ============================================================
# 셀47-2: tank_autonomy/decide/planning/m5/world.py  (M5 원거리 시나리오의 고정값: 적 영역, 출발·도착, 맵 이름)
#  - 적 영역·출발·도착은 팀원 코드(experiments/planning/m5/enemy_far/area.py, enemy_scenarios.py)와 같은 값 (사용자 결정: 팀원 코드 값을 씀)
#  - 우리 전차는 적 영역을 안다 (사용자 결정 2026-12-22). 예측을 자를 때는 영역 바깥 AREA_PAD m 까지 남김
#  - 적 시작은 영역 서쪽 (사용자 결정 2026-12-22)
# ============================================================
import itertools
import math
import os

AREA_POLY = [(0.0, 0.0), (130.0, 0.0), (130.0, 85.0), (87.0, 85.0), (87.0, 140.0), (0.0, 140.0)]
AREA_PAD = 15.0  # 모의에서 적이 영역을 이만큼까지 벗어난 적이 있음
START = (280.0, 30.0)  # 우리 출발 (팀원 PLAYER_START)
FINISH = (10.0, 290.0)  # 우리 도착 (팀원 PLAYER_GOAL)
ENEMY_START = (
    14.0,
    18.0,
)  # 적 시작: 영역 서쪽, 평평한 곳 (경사 1° 안) (experiments/planning/m5/make_m5_map.py 에서 경사·장애물 확인)
MAP_NAME = "m5_far"
ENEMY_V = 19.3 * 0.6  # 팀원 적 전진 세기 0.6 -> 약 11.6 m/s (M4 실측: 속도 = 19.3 x W 세기)

# 가림 벽: 집 4채를 남북으로 붙여 세움 (상자 가운데, 돌림 0° = 가로 7 x 세로 8). 맵(make_m5_map)과 적 복사본(hide_pass)이 같이 씀
#   서쪽 능선 동쪽 비탈 (x 40). 그 서쪽 능선 꼭대기(높이 약 17 m) 길을 적이 지나감
#   1차안(집 7채 대각선, 가운데 (100, 70))은 우리 경로에서 적이 보일 자리의 63% 를 가려서 버림 -> 이 벽은 약 6%
HIDE_N, HIDE_C = 4, (40.0, 67.0)
HIDE_WALL = [(HIDE_C[0], HIDE_C[1] + (k - 1.5) * 8.0) for k in range(HIDE_N)]
HIDE_LANE = [
    (HIDE_C[0] - 11, HIDE_C[1] - 20),
    (HIDE_C[0] - 11, HIDE_C[1] + 20),
]  # 벽 서쪽 11 m 옆 길, 40 m
HIDE_STOP = 1.0  # 적이 길 가운데에서 멈추는 시간 (초). 모의: 0초면 가림 4.4 ~ 16초로 들쭉날쭉, 1.5초면 6 ~ 7초 -> 1초


def in_area(x, z, pad=0.0):
    """적 영역(ㄴ자) 안인가. pad > 0 이면 그만큼 넓힌 영역"""
    return (-pad <= x <= 130.0 + pad and -pad <= z <= 85.0 + pad) or (
        -pad <= x <= 87.0 + pad and -pad <= z <= 140.0 + pad
    )


def area_gap(p):
    """점과 적 영역 사이 거리 (안이면 0)"""
    if in_area(*p):
        return 0.0
    best = math.inf
    pts = AREA_POLY + AREA_POLY[:1]
    for a, b in itertools.pairwise(pts):
        dx, dz = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / (dx * dx + dz * dz)))
        best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dz))
    return best


# ---- 셀49-4: 케이스 실험 (사용자 결정 2026-12-22: 팀 맵 far_map 그대로 + 적 영역을 맵 가운데 원으로)
#  환경 변수 M5_CASE=c1 이면 위 값을 덮어씀 (experiments/planning/m5/lab.CASES 와 같은 값). 없으면 예전 배치 그대로
CASE = os.environ.get("M5_CASE", "")
if CASE == "c1":
    # 셀49-6 (사용자 2026-12-22): 맵 = m5_random.map, 적 영역을 조금 좁힘 55 -> 45 m
    MAP_NAME = "m5_random"
    AREA_C, AREA_R = (150.0, 150.0), 45.0
    # 반시계 방향 (적 복사본이 '진행 방향 왼쪽 = 안쪽' 으로 경계 법선을 만듦). 시계 방향이면 법선이 바깥을 향해
    # 경계 복귀가 오히려 밖으로 밀어냄 -> 실제 실행에서 원 밖 최대 24~31 m (2026-12-22 고침)
    AREA_POLY = [
        (
            AREA_C[0] + AREA_R * math.cos(math.radians(a)),
            AREA_C[1] + AREA_R * math.sin(math.radians(a)),
        )
        for a in range(0, 360, 10)
    ]
    AREA_PAD = 10.0
    ENEMY_START = (150.0, 150.0)

    def in_area(x, z, pad=0.0):
        return math.hypot(x - AREA_C[0], z - AREA_C[1]) <= AREA_R + pad

    def area_gap(p):
        return max(0.0, math.hypot(p[0] - AREA_C[0], p[1] - AREA_C[1]) - AREA_R)


# ---- 셀49-19: 케이스 c2 (사용자 손그림 2026-12-23): 출발 왼쪽 아래, 도착 오른쪽 위, 적 영역 = 오른쪽 아래 (굽은 경계선 오른쪽)
#  종이(300 x 300 m 로 봄)의 선을 읽어 옮긴 꼭짓점. 반시계 방향 (적 복사본 경계 법선 규칙)
#  셀49-20: 맵 끝(x 300, z 0)에 붙은 변은 MAP_EDGE_IN m 안쪽으로 (실제 1223_160733: 적이 (154, 0)·(300, 157) 맵 끝에 부딪힘)
MAP_EDGE_IN = 8.0
C2_POLY = [
    (150.0, MAP_EDGE_IN),
    (300.0 - MAP_EDGE_IN, MAP_EDGE_IN),
    (300.0 - MAP_EDGE_IN, 152.0),
    (274.0, 152.0),
    (251.0, 149.0),
    (236.0, 138.0),
    (224.0, 126.0),
    (213.0, 120.0),
    (200.0, 107.0),
    (186.0, 90.0),
    (170.0, 81.0),
    (148.0, 60.0),
    (140.0, 37.0),
]


def _in_poly(poly, x, z):
    inside = False
    for (x1, z1), (x2, z2) in zip(poly, poly[1:] + poly[:1]):
        if (z1 > z) != (z2 > z) and x < x1 + (z - z1) * (x2 - x1) / (z2 - z1):
            inside = not inside
    return inside


if CASE == "c2":
    MAP_NAME = "m5_random"
    AREA_POLY = C2_POLY
    AREA_PAD = 10.0
    START = (27.0, 17.0)  # 그림 Start (평지 높이 8 m, 장애물 26 m 밖)
    FINISH = (260.0, 285.0)  # 그림 Finish (높이 9 m, 장애물 37 m 밖)
    ENEMY_START = (
        270.0,
        40.0,
    )  # 영역 안 평평한 곳 (높이 10 m, 장애물 25 m 밖). 영역 가운데 골짜기(x 240, 높이 2~3 m)는 피함

    def in_area(x, z, pad=0.0):
        return _in_poly(AREA_POLY, x, z) or (pad > 0 and area_gap((x, z)) <= pad)

    def area_gap(p):
        if _in_poly(AREA_POLY, p[0], p[1]):
            return 0.0
        best = math.inf
        for a, b in zip(AREA_POLY, AREA_POLY[1:] + AREA_POLY[:1]):
            dx, dz = b[0] - a[0], b[1] - a[1]
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / (dx * dx + dz * dz)))
            best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dz))
        return best
