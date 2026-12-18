# ============================================================
# 셀35: tank_autonomy/decide/planning/m3/safe_checkpoint.py  (M3-3 안전 진지 선택 + 후진)
#  - 왜 필요한가
#      1) M2는 '가장 빨리 도착하는 진지'를 골랐음 -> 그런데 그 진지가 적에게 보이면 숨은 게 아님
#         -> 진지 중심 + 좌우 2(전차 폭 절반)의 3점이 '모두' 적에게 안 보이는 진지만 후보
#            (좌우 = 적->진지 방향에 수직. 몸통 한쪽이 벽 밖으로 삐져나와 보이는 경우를 막음)
#      2) 점수 = 도착 시간 + 노출 시간 × 가중치  -> 가까워도 가는 길에 오래 보이면 손해
#      3) 도착 시간은 M2의 eta_of(실측 0.8초 오차까지 맞춘 것)를 그대로 재사용
#         경로 탐색에는 셀27의 노출 비용(cost_map)을 넣어서 '그림자로 돌아가는 길'을 만듦
#      4) 경로 다듬기(smooth_safe): 기존 smooth_path는 장애물만 보고 직선으로 펴서
#         그림자로 돌아간 길을 다시 보이는 곳으로 펴 버릴 수 있음
#         -> '펴도 노출이 늘지 않을 때만' 펴는 다듬기를 새로 씀
#      5) [셀35 추가] 후진: 숨는 자리가 뒤쪽이면 '크게 돌고 전진'보다 '조금 돌고 후진'이 빠름
#         (셀33 시험: 뒤쪽 4m 자리에 가려고 144° 회전 -> 7초 노출)
#         -> 진지마다 전진 도착 시간과 후진 도착 시간을 둘 다 계산해서 빠른 쪽을 고름
#         -> 후진 = '차체 방향 + 180°를 앞이라고 보고, 최고 8.4 / 가속 2.4로 달리는 것'
#            (셀34 실측: 후진 최고 8.4, 가속 2.4, 제동은 전진과 같음, 차체 방향 유지)
#            -> M2의 eta_of를 그대로 재사용 (방향만 뒤집고 속도·가속만 바꿔서)
#         -> 출발 지연 0.5초(명령 후 한 틱 뒤에 움직임, 셀34 실측)를 전진·후진 모두에 더함
#  - 숨을 진지가 하나도 없으면(시나리오상 거의 없음): 전체 진지 중 점수 최소를 고르고 safe=False 표시
#  - 단독 실행(자체 점검): python -m tank_autonomy.decide.planning.m3.safe_checkpoint
# ============================================================
import heapq
import itertools
import math
import time
from dataclasses import dataclass, field

from tank_autonomy.decide.planning.common.astar import NEIGHBORS, astar, cells_in_radius
from tank_autonomy.decide.planning.common.config import TANK_SPEED
from tank_autonomy.decide.planning.common.smoothing import path_length
from tank_autonomy.decide.planning.m2.checkpoint import (
    ACCEL,
    ETA_TOL,
    TURN_RATE,
    eta_of,
    keeps_speed,
    travel_time,
    usable_checkpoints,
)
from tank_autonomy.decide.planning.m3.los import ENEMY_RANGE, can_see
from tank_autonomy.decide.planning.m3.risk_map import build_exposure

HIDE_SPREAD = 2.0  # 진지 중심에서 좌우로 이만큼 떨어진 점도 숨어 있어야 함 (전차 폭 절반)
EXPOSURE_WEIGHT = 1.0  # 점수 = 도착 시간 + 노출 시간 × 이 값 (노출 1초 = 도착 1초만큼 손해)
PRUNE_FACTOR = 1.1  # 탐색 조기 종료 여유 (다듬은 경로가 칸 경로보다 짧아질 수 있어서)
SAMPLE_STEP = 0.5  # 선분 위 노출 / 막힘을 확인하는 간격 (unit)
USE_REVERSE = True  # 후진도 후보로 계산할지
REV_SPEED = 8.4  # 후진 최고 속도 (셀34 실측)
REV_ACCEL = 2.4  # 후진 가속 (셀34 실측)
START_DELAY = 0.5  # 정지 상태에서 명령 후 움직이기 시작할 때까지 (셀34 실측, 한 틱)


@dataclass
class SafeChoice:
    """안전 진지 선택 결과"""

    found: bool
    checkpoint: object = None
    index: int = -1  # 원래 진지 목록에서 몇 번째
    waypoints: list = field(default_factory=list)
    length: float = 0.0
    eta_sec: float = math.inf  # 도착 시간 (M2 eta_of)
    exposure_len: float = 0.0  # 가는 길에 적에게 보이는 거리
    exposure_sec: float = 0.0  # 가는 길에 적에게 보이는 시간
    score: float = math.inf  # 도착 시간 + 노출 시간 × 가중치
    safe: bool = False  # True: 숨는 진지 / False: 숨을 곳이 없어서 노출 최소 진지
    n_hidden: int = 0  # 숨을 수 있는 진지 수
    n_total: int = 0  # 들어갈 수 있는 진지 수
    turn_deg: float = 0.0
    keep_speed: bool = False
    reverse: bool = False  # True: 후진으로 감
    eta_fwd: float = math.inf  # 전진으로 갈 때 도착 시간 (비교용)
    eta_rev: float = math.inf  # 후진으로 갈 때 도착 시간 (비교용)
    elapsed_ms: float = 0.0
    message: str = ""


# ---------------- 1) 진지가 숨어 있나 ----------------
def hide_points(cp_pos, enemy, spread=HIDE_SPREAD):
    """진지 중심 + 적->진지 방향에 수직으로 좌우 spread 떨어진 2점 = 3점"""
    dx, dz = cp_pos[0] - enemy[0], cp_pos[1] - enemy[1]
    n = math.hypot(dx, dz) or 1.0
    px, pz = -dz / n, dx / n  # 수직 방향 (단위 벡터)
    return [
        cp_pos,
        (cp_pos[0] + px * spread, cp_pos[1] + pz * spread),
        (cp_pos[0] - px * spread, cp_pos[1] - pz * spread),
    ]


def is_hidden(cp, enemy, obstacles, rng=ENEMY_RANGE, spread=HIDE_SPREAD):
    """3점 모두 적에게 안 보이면 True"""
    return all(not can_see(enemy, p, obstacles, rng) for p in hide_points(cp.pos, enemy, spread))


def hidden_checkpoints(checkpoints, enemy, obstacles, rng=ENEMY_RANGE, spread=HIDE_SPREAD):
    return [cp for cp in checkpoints if is_hidden(cp, enemy, obstacles, rng, spread)]


# ---------------- 2) 선분 위 노출 / 막힘 ----------------
def _samples(a, b, step=SAMPLE_STEP):
    n = max(1, math.ceil(math.dist(a, b) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)], n


def _cell_vis(grid, vis, p):
    c = grid.to_cell(p)
    if 0 <= c[0] < vis.shape[0] and 0 <= c[1] < vis.shape[1]:
        return bool(vis[c])
    return False


def seg_free(grid, a, b):
    """a->b 직선이 막힌 칸(부풀린 장애물)을 안 지나가나"""
    pts, _ = _samples(a, b, 0.25 * grid.cell)
    return not any(grid.is_blocked_cell(grid.to_cell(p)) for p in pts)


def seg_exposure(grid, vis, a, b):
    """a->b 직선 중 적에게 보이는 거리"""
    pts, n = _samples(a, b)
    d = math.dist(a, b) / n
    return sum(d for p in pts[1:] if _cell_vis(grid, vis, p))


def polyline_exposure(grid, vis, wps):
    """경로점 리스트 전체의 노출 거리"""
    return sum(seg_exposure(grid, vis, wps[i], wps[i + 1]) for i in range(len(wps) - 1))


def smooth_safe(grid, cells, start, vis, tol=0.5):
    """
    노출을 늘리지 않는 경로 다듬기
      - 지금 점 i에서 앞으로 한 칸씩 늘려 가며, 직선 i->j가
        ① 막힌 칸을 안 지나고 ② 노출이 원래 칸 경로(i~j)보다 tol 이상 늘지 않으면 계속 늘림
      - 안 되는 순간 직전 점을 경로점으로 확정
    """
    pts = [grid.to_pos(c) for c in cells]
    if start is not None:
        pts[0] = (float(start[0]), float(start[1]))
    if len(pts) < 3:
        return pts
    cum = [0.0]  # 원래 칸 경로의 누적 노출 거리
    for a, b in itertools.pairwise(pts):
        cum.append(cum[-1] + seg_exposure(grid, vis, a, b))

    out, i, n = [pts[0]], 0, len(pts)
    while i < n - 1:
        j = i + 1
        while j + 1 < n:
            k = j + 1
            if not seg_free(grid, pts[i], pts[k]):
                break
            if seg_exposure(grid, vis, pts[i], pts[k]) > (cum[k] - cum[i]) + tol:
                break
            j = k
        out.append(pts[j])
        i = j
    return out


# ---------------- 3) 안전 진지 고르기 ----------------
def eta_forward(wps, heading, cp, v0=0.0, lead=0.0, brake_sec=0.0, speed=TANK_SPEED):
    """전진 도착 시간 (M2 eta_of) + 정지 출발이면 출발 지연"""
    eta, turn, length = eta_of(
        wps,
        heading,
        speed,
        TURN_RATE,
        ACCEL,
        v0=v0,
        lead=lead,
        brake_sec=brake_sec,
        arrive_radius=cp.radius,
    )
    if not keeps_speed(turn, v0):
        eta += START_DELAY
    return eta, turn, length


def eta_reverse(wps, heading, cp, v0=0.0, brake_sec=0.0):
    """
    후진 도착 시간: 차체 뒤쪽(heading + 180°)을 앞으로 보고 후진 속도·가속으로 eta_of 계산
      - 달리던 중이면 먼저 멈춰야 하므로 '정지에서 출발'로 계산 (brake_sec 동안 제동)
    """
    if heading is None:
        return math.inf, 0.0, path_length(wps)
    back = (heading + 180.0) % 360
    eta, turn, length = eta_of(
        wps,
        back,
        REV_SPEED,
        TURN_RATE,
        REV_ACCEL,
        v0=0.0,
        lead=0.0,
        brake_sec=brake_sec if v0 > 1.0 else 0.0,
        arrive_radius=cp.radius,
    )
    return eta + START_DELAY, turn, length


def _score(grid, vis, wps, heading, cp, v0, lead, brake_sec, weight, speed):
    """점수 = min(전진, 후진) 도착 시간 + 노출 시간 × 가중치"""
    eta_f, turn_f, length = eta_forward(wps, heading, cp, v0, lead, brake_sec, speed)
    eta_r, turn_r = (math.inf, 0.0)
    if USE_REVERSE:
        eta_r, turn_r, _ = eta_reverse(wps, heading, cp, v0, brake_sec)
    rev = eta_r < eta_f
    eta, turn = (eta_r, turn_r) if rev else (eta_f, turn_f)
    e_len = polyline_exposure(grid, vis, wps)
    e_sec = e_len / (REV_SPEED if rev else speed)  # 후진은 느려서 같은 거리도 더 오래 노출
    return eta + weight * e_sec, eta, e_len, e_sec, turn, length, rev, eta_f, eta_r


def choose_safe(
    grid,
    pos,
    checkpoints,
    heading,
    enemy,
    obstacles,
    exposure=None,
    rng=ENEMY_RANGE,
    v0=0.0,
    lead=0.0,
    brake_sec=0.0,
    weight=EXPOSURE_WEIGHT,
    spread=HIDE_SPREAD,
    speed=TANK_SPEED,
):
    """
    안전 진지 선택 (Dijkstra 1번 + 진지마다 처음 닿을 때 점수 계산)
      pos, heading, v0, lead, brake_sec : M2 choose_fastest와 같은 뜻
      enemy, obstacles                  : 적 위치, 원래 크기 장애물
      exposure                          : 셀27 ExposureMap (없으면 여기서 만듦)
    """
    t0 = time.perf_counter()
    em = exposure or build_exposure(grid, enemy, obstacles, rng)
    usable = usable_checkpoints(grid, checkpoints)
    hidden = hidden_checkpoints(usable, enemy, obstacles, rng, spread)
    safe = bool(hidden)
    cps = hidden if safe else usable
    if not cps:
        return SafeChoice(False, message="쓸 수 있는 진지가 없어요")

    goal_cells = {}
    for i, cp in enumerate(cps):
        for c in cells_in_radius(grid, cp.pos, cp.radius):
            goal_cells.setdefault(c, i)
    s = grid.to_cell(pos)
    if grid.is_blocked_cell(s):
        return SafeChoice(False, message=f"출발점 {pos}이 막힌 칸이에요")

    factor = em.factor
    open_q, g_cost, parent, reached, best = [(0.0, s)], {s: 0.0}, {}, set(), None
    while open_q:
        gc, c = heapq.heappop(open_q)
        if gc > g_cost.get(c, math.inf):
            continue
        # 비용 gc = 길이 + (배수-1) × 노출길이 <= 배수 × 길이  ->  길이 >= gc / 배수 (점수의 하한)
        if best and travel_time(gc / (factor * PRUNE_FACTOR), speed, ACCEL, v0) >= best[0]:
            break
        if c in goal_cells and goal_cells[c] not in reached:
            i = goal_cells[c]
            reached.add(i)
            cells = [c]
            while cells[-1] in parent:
                cells.append(parent[cells[-1]])
            cells.reverse()
            wps = smooth_safe(grid, cells, pos, em.vis)
            sc = _score(grid, em.vis, wps, heading, cps[i], v0, lead, brake_sec, weight, speed)
            if best is None or sc[0] < best[0]:
                best = sc + (i, wps)
            if len(reached) == len(cps):
                break
        for dx, dz, step in NEIGHBORS:
            nc = (c[0] + dx, c[1] + dz)
            if grid.is_blocked_cell(nc):
                continue
            if (
                dx
                and dz
                and (
                    grid.is_blocked_cell((c[0] + dx, c[1]))
                    or grid.is_blocked_cell((c[0], c[1] + dz))
                )
            ):
                continue
            ng = gc + step * (1.0 + float(em.cost_map[nc]))
            if ng < g_cost.get(nc, math.inf):
                g_cost[nc] = ng
                parent[nc] = c
                heapq.heappush(open_q, (ng, nc))

    elapsed = (time.perf_counter() - t0) * 1000
    if best is None:
        return SafeChoice(
            False,
            n_hidden=len(hidden),
            n_total=len(usable),
            elapsed_ms=elapsed,
            message="갈 수 있는 진지가 없어요",
        )
    score, eta, e_len, e_sec, turn, length, rev, eta_f, eta_r, i, wps = best
    cp = cps[i]
    msg = "ok" if safe else "숨을 수 있는 진지가 없어서 노출 최소 진지를 고름"
    return SafeChoice(
        True,
        cp,
        checkpoints.index(cp),
        wps,
        length,
        eta,
        e_len,
        e_sec,
        score,
        safe,
        len(hidden),
        len(usable),
        turn,
        (not rev) and keeps_speed(turn, v0),
        rev,
        eta_f,
        eta_r,
        elapsed,
        msg,
    )


# ---------------- 4) 정답 순위 / 판정 (검증용) ----------------
def oracle_safe(
    grid,
    pos,
    checkpoints,
    heading,
    enemy,
    obstacles,
    exposure=None,
    rng=ENEMY_RANGE,
    v0=0.0,
    lead=0.0,
    brake_sec=0.0,
    weight=EXPOSURE_WEIGHT,
    spread=HIDE_SPREAD,
    speed=TANK_SPEED,
):
    """숨는 진지마다 A*를 따로 돌려 점수 계산 -> [(진지, 점수, 도착, 노출초), ...] 점수 순"""
    em = exposure or build_exposure(grid, enemy, obstacles, rng)
    usable = usable_checkpoints(grid, checkpoints)
    cps = hidden_checkpoints(usable, enemy, obstacles, rng, spread) or usable
    rows = []
    for cp in cps:
        r = astar(grid, pos, cp.pos, em.cost_map, goal_radius=cp.radius)
        if not r.found:
            rows.append((cp, math.inf, math.inf, math.inf))
            continue
        wps = smooth_safe(grid, r.cells, pos, em.vis)
        sc = _score(grid, em.vis, wps, heading, cp, v0, lead, brake_sec, weight, speed)
        rows.append((cp, sc[0], sc[1], sc[3]))
    rows.sort(key=lambda row: row[1])
    return rows


def judge_safe(choice, rows, tol=ETA_TOL):
    """고른 진지 점수가 정답(1등)과 tol초 이내면 성공"""
    if not choice.found:
        return False, f"실패: 진지를 못 고름 ({choice.message})"
    if not rows or math.isinf(rows[0][1]):
        return False, "실패: 갈 수 있는 진지가 없음"
    best_cp, best_sc = rows[0][0], rows[0][1]
    mine = next((r for r in rows if r[0].id == choice.checkpoint.id), None)
    if mine is None:
        return False, f"실패: {choice.checkpoint.id}는 후보(숨는 진지)가 아님"
    if mine[1] - best_sc <= tol:
        return True, f"성공: {choice.checkpoint.id} = 정답 {best_cp.id} (점수 {mine[1]:.1f})"
    return (
        False,
        f"실패: {choice.checkpoint.id}(점수 {mine[1]:.1f}) / 정답 {best_cp.id}(점수 {best_sc:.1f})",
    )


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
    from tank_autonomy.decide.planning.m2.checkpoint import choose_fastest
    from tank_autonomy.decide.planning.m2.wall_checkpoints import (
        checkpoints_from_walls,
        split_walls,
    )

    def wall(cx, cz, vertical, name):
        """Wall 2x5 = 20 x 0.7"""
        if vertical:
            return Obstacle(name, cx - 0.35, cx + 0.35, cz - 10, cz + 10)
        return Obstacle(name, cx - 10, cx + 10, cz - 0.35, cz + 0.35)

    def house(cx, cz, name):
        return Obstacle(name, cx - 4, cx + 4, cz - 3.5, cz + 3.5)

    # 시험 지도: 적은 북쪽 (150, 250). 우리 전차는 (100, 150)에서 동쪽(90°)으로 달리다 적 발견
    obstacles = [
        wall(130, 150, False, "WA"),
        wall(70, 190, True, "WB"),
        wall(150, 100, False, "WC"),
        house(110, 120, "H1"),
    ]
    walls, _ = split_walls(obstacles)
    cps = checkpoints_from_walls(walls)
    m = MapData("m3_safe_selftest", 300, (100, 150), (280, 20), obstacles, cps)
    g = build_grid(m)
    enemy, pos, heading = (150.0, 250.0), (100.0, 150.0), 90.0

    em = build_exposure(g, enemy, obstacles)
    usable = usable_checkpoints(g, cps)
    print("1) 진지 후보와 숨음 여부 (3점 모두 안 보여야 숨음)")
    for cp in usable:
        print(
            f"     {cp.id}: ({cp.x:5.1f}, {cp.z:5.1f})  {'숨음' if is_hidden(cp, enemy, obstacles) else '보임'}"
        )

    m2 = choose_fastest(g, pos, cps, heading)
    print(
        f"2) M2 (시간만)   : {m2.checkpoint.id} / 예상 {m2.eta_sec:.1f}초 / "
        f"진지가 {'숨음' if is_hidden(m2.checkpoint, enemy, obstacles) else '보임 <- 적에게 노출된 진지'}"
    )

    ch = choose_safe(g, pos, cps, heading, enemy, obstacles, exposure=em)
    print(
        f"3) M3 (안전 진지): {ch.checkpoint.id} / 도착 {ch.eta_sec:.1f}초 + 노출 {ch.exposure_sec:.1f}초 "
        f"= 점수 {ch.score:.1f} / 숨는 진지 {ch.n_hidden}/{ch.n_total}개 / 판단 {ch.elapsed_ms:.0f} ms"
    )
    ok, msg = judge_safe(ch, oracle_safe(g, pos, cps, heading, enemy, obstacles, exposure=em))
    print(f"4) 정답 비교     : {msg}")

    # 5) [셀35] 후진 확인: 셀33 시뮬레이터 시험과 같은 상황
    #    근거리 맵 E 바위 줄, 적 (180,75), 우리 (120, 27.2) 북쪽(0°)을 보고 정지 -> 숨는 자리는 뒤쪽 약 4~5m
    from tank_autonomy.decide.planning.m3.hide_spots import hide_spots

    rocks = [
        (128.4, 133.4, 28.3, 32.3),
        (131.5, 136.5, 30.4, 34.4),
        (136.7, 141.7, 32.5, 36.5),
        (140.2, 145.2, 34.0, 38.0),
        (145.4, 150.4, 32.5, 36.5),
        (149.1, 154.1, 30.4, 34.4),
        (151.0, 156.0, 27.3, 31.3),
    ]
    obs2 = [Obstacle(f"sim_{i:02d}", *b) for i, b in enumerate(rocks)]
    g2 = build_grid(MapData("rev_selftest", 300, (120, 10), (120, 250), obs2))
    e2, p2 = (180.0, 75.0), (120.0, 27.2)
    spots = hide_spots(obs2, e2, g2)
    r1 = choose_safe(g2, p2, spots, 0.0, e2, obs2)
    print(
        f"5) 후진 확인     : {r1.checkpoint.id} ({r1.checkpoint.x:.1f}, {r1.checkpoint.z:.1f}) / "
        f"{'후진' if r1.reverse else '전진'} / 전진 {r1.eta_fwd:.1f}초 vs 후진 {r1.eta_rev:.1f}초  "
        f"<- 후진이 더 빨라야 OK"
    )
