# ============================================================
# 셀40-3: tank_autonomy/decide/planning/m3/random_place.py  (M3 랜덤 배치: 번호(seed) -> 우리 출발·목적지·적 자리·적 처음 포신)
#  - 왜 필요한가
#      P1~P4는 손으로 고른 4가지 배치 -> 그 자리에 맞춰 고친 것인지, 처음 보는 자리에서도 되는지 알 수 없음
#      -> 우리와 적을 맵에 랜덤으로 떨궈서 시험. 같은 번호는 늘 같은 배치 (실패한 판을 다시 돌릴 수 있음)
#  - 거르는 것 = M3 정의에 필요한 것만
#      1) 두 자리와 목적지가 장애물 위·옆(계획용 막힌 칸)이 아니고, 경로(A*)가 있음
#      2) 출발할 때는 안 보이고, 경로로 15 m 넘게 간 뒤 처음 보임 (= 가다가 갑자기 나타남)
#      3) 처음 보인 뒤 8 m 동안 계속 보임 (틱 0.55초 사이에 반짝하고 지나가는 곳 제외)
#      4) 발견 거리 50~140 m / 서로 겨눌 수 있음 (경사 한계, 셀38)
#      5) 적 처음 포신 = 적 -> 발견 예상 지점에서 132° (P1~P3과 같은 기준, 좌우 어느 쪽인지는 랜덤)
#  - 일부러 안 거르는 것: '우리가 숨을 수 있나'
#      -> 이것까지 거르면 성공할 배치만 고르는 셈. 숨을 데가 없는 배치의 실패도 결과임
#  - 우리 포신 처음 방향(한 틱 불리)은 sim_stage3가 P1~P3처럼 자동으로 맞춤
#  - 40-1에서 바뀐 점 (실제 시험 R5324: 우리 (264,106), 적 (86,236) -> 맵 밖 빈 지형에서 27초 넘게 달려도 적이 안 나옴)
#      a) 원인: 떨구는 범위를 지형 전체(20~280)로 잡음. near_map의 장애물은 x 37~158, z 29~271 에만 있음
#      b) 고침: 우리·적·목적지 모두 맵 안(x 40~200, z 20~270, P1~P3 자리를 포함하는 범위)
#               + 두 전차 출발 거리 130 m 이내 + 60 m 가기 전에 적이 나타남 + 발견 거리 50~100 m
#      (조건이 바뀌어서 같은 번호라도 40 때와 다른 배치가 나옴)
#  - 40-2에서 바뀐 점 (물을 몰라서 우리·적·목적지가 강이나 호수에 떨어질 수 있었음)
#      c) 우리 출발·적·목적지가 물이거나, 목적지까지 경로가 물을 지나는 배치는 뺌 (물 = DEM 으로 판별, tank_autonomy/decide/planning/common/water.py)
#  - 40-3에서 바뀐 점 (실제 시험: 물은 뺐는데 자갈 물가에 떨어질 수 있었음)
#      d) 우리 출발·적·목적지와 경로 모두 '떨궈도 되는 땅' 안 (water.is_start_ok: 물 + 자갈 물가 + 절벽 제외)
#  - 실행: python -m tank_autonomy.decide.planning.m3.random_place        (새 번호를 뽑고, 두 서버 명령을 출력)
#          python -m tank_autonomy.decide.planning.m3.random_place 17     (17번 배치의 명령을 다시 출력)
# ============================================================
import math
import random
import sys
from functools import lru_cache

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.common.water import is_start_ok
from tank_autonomy.decide.planning.m3 import duel

X_LO, X_HI = 40, 200  # 떨구는 범위 = near_map 안 (40-1)
Z_LO, Z_HI = 20, 270
MAX_START = 130.0  # 두 전차 출발 거리 최대
MAX_RUN = 60.0  # 처음 보이기 전에 가는 최대 거리
MIN_TRIP = 120.0  # 출발 ~ 목적지 최소 거리
MIN_RUN = 15.0  # 처음 보이기 전에 가는 최소 거리
MIN_SEEN = 8.0  # 처음 보인 뒤 계속 보여야 하는 거리
DIST_MIN, DIST_MAX = 50.0, 100.0  # 발견 거리
YAW_OFF = 132.0  # 적 처음 포신이 벗어나는 각도 (T적 약 4.4초)
MAX_TRIES = 20000


def _bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def _walk(wps, step=0.5):
    """경로를 따라 step m 간격의 (간 거리, 자리)"""
    s = 0.0
    for a, b in zip(wps[:-1], wps[1:]):
        L = math.dist(a, b)
        n = max(1, int(math.ceil(L / step)))
        for k in range(n):
            f = k / n
            yield s + L * f, (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
        s += L
    yield s, tuple(wps[-1])


def _detect_point(wps, enemy, boxes):
    """경로에서 발견 예상 지점. 조건(15 m 뒤 처음 보임 + 8 m 계속 보임)이 안 맞으면 None"""
    first, det = None, None
    for s, p in _walk(wps):
        vis = duel.line_visible(enemy, p, boxes)
        if first is None:
            if vis:
                if not MIN_RUN <= s <= MAX_RUN:
                    return None
                first = s
            continue
        if not vis:
            return None
        v0 = min(duel.FWD_MAX, math.sqrt(2 * duel.FWD_ACC * first))
        if (
            det is None and s >= first + v0 * duel.TICK / 2
        ):  # 실제 발견은 평균 반 틱 뒤 (sim_stage3와 같게)
            det = p
        if s >= first + MIN_SEEN:
            return det or p
    return None


@lru_cache(maxsize=None)
def make_placement(seed):
    """번호 -> sim_stage3 PLACEMENTS 와 같은 모양의 dict"""
    mp = next(iter((ROOT / "data" / "maps").rglob("near_map.map")))
    obs = duel.boxes_from_map(mp)
    grid = build_grid(MapData("random", 300, (0, 0), (0, 0), obs))
    boxes = duel.shrink_boxes(obs)
    T = get_terrain()
    rng = random.Random(seed)

    def pt():
        return (
            float(rng.randint(X_LO, X_HI)),
            float(rng.randint(Z_LO, Z_HI)),
        )  # 정수 좌표 (적 서버 명령에 그대로 씀)

    for _ in range(MAX_TRIES):
        blue, goal, red = pt(), pt(), pt()
        side = rng.choice((-1, 1))
        if math.dist(blue, goal) < MIN_TRIP or any(
            grid.is_blocked_pos(p) or not is_start_ok(*p) for p in (blue, goal, red)
        ):
            continue
        if not DIST_MIN <= math.dist(blue, red) <= MAX_START or duel.line_visible(red, blue, boxes):
            continue
        r = astar(grid, blue, goal)
        if not r.found:
            continue
        wps = smooth_path(grid, r.cells, blue, goal)
        if not all(
            X_LO <= x <= X_HI and Z_LO <= z <= Z_HI for x, z in wps
        ):  # 경로도 맵 밖으로 안 나감
            continue
        if not all(is_start_ok(*p) for _, p in _walk(wps, 1.0)):  # 가는 길에 물·물가 (40-3)
            continue
        det = _detect_point(wps, red, boxes)
        if det is None or not DIST_MIN <= math.dist(det, red) <= DIST_MAX:
            continue
        # 실제 발견 지점은 예상과 몇 m 다름 -> 주변 3 m까지 서로 겨눌 수 있어야 함 (경계 자리는 '무효' 판이 됨, 40-1)
        near = [(det[0] + a, det[1] + b) for a, b in ((0, 0), (3, 0), (-3, 0), (0, 3), (0, -3))]
        if not all(T.can_aim(red, q)[0] and T.can_aim(q, red)[0] for q in near):
            continue
        yaw = float(round(_bearing(red, det) + side * YAW_OFF) % 360)
        return {
            "blue": (blue[0], 10.0, blue[1]),
            "red": (red[0], 10.0, red[1]),
            "goal": goal,
            "enemy_yaw": yaw,
            "memo": f"랜덤 {seed}번: 우리 ({blue[0]:.0f},{blue[1]:.0f}) -> ({goal[0]:.0f},{goal[1]:.0f}) / "
            f"적 ({red[0]:.0f},{red[1]:.0f}) / 발견 예상 ({det[0]:.0f},{det[1]:.0f}) 거리 약 {math.dist(det, red):.0f}",
        }
    raise RuntimeError(f"{seed}번: {MAX_TRIES}번 떨궈도 M3 조건에 맞는 배치가 없음 -> 다른 번호로")


if __name__ == "__main__":
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else random.randint(1, 9999)
    c = make_placement(seed)
    pre = f'cd "{ROOT}"; & "{sys.executable}" -m '
    print(c["memo"])
    print("\n[1] 적 서버 (터미널 1)")
    print(
        f"{pre}experiments.planning.tools.enemy_turret {c['enemy_yaw']:.0f} {c['red'][0]:.0f} {c['red'][2]:.0f} 0"
    )
    print("\n[2] 우리 서버 (터미널 2)")
    print(f"{pre}experiments.planning.m3.sim_stage3 R{seed}")
    print("\n[3] 시뮬레이터: Versus -> Load Map(near_map.map) -> Start")
