# ============================================================
# 셀14-6: tank_autonomy/decide/planning/m2/checkpoint.py  (STOP 정지 거리 실측 반영: 반응 지연 0)
#  - M2 진지 찾기
#  - choose_nearest()    : 경로 '길이' 기준 가장 가까운 진지 (Dijkstra 1번)        <- 기존 (테스트용 유지)
#  - choose_fastest()    : 도착 '시간' 기준 가장 빠른 진지                          <- 실제 주행용
#                          출발 방식 2가지 중 진지마다 맞는 쪽으로 계산
#                            - 속도 유지: 처음 꺾기가 KEEP_DEG 이하 -> 제동 없이 지금 속도로 계속
#                            - 제동 후 회전: 그 외 -> STOP으로 멈추면서 회전, 0부터 다시 가속
#                          + 코너 감속 / 정지회전 / 진지 앞 감속을 '주행 제어와 같은 규칙'으로 틱 단위 모의 계산
#  - corner_limit() / need_brake() / need_brake_arrive(): 코너·진지 앞 감속 규칙
#                                     (주행 코드 sim_stage2_random도 이걸 그대로 씀)
#  - outside_zones()     : 위험 구역 안(반경 + 진지 반경 + 여유)에 있는 진지 제외     <- 새로
#  - choose_by_straight(): 자로 잰 직선거리로 고르기 (비교용)
#  - oracle() / judge()          : 길이 기준 정답 순위 / 판정
#  - oracle_eta() / judge_eta()  : 시간 기준 정답 순위 / 판정
#  - 단독 실행: python -m tank_autonomy.decide.planning.m2.checkpoint
# ============================================================
import heapq
import math
import time
from dataclasses import dataclass, field

from tank_autonomy.decide.planning.common.astar import (
    NEIGHBORS,
    astar,
    cells_in_radius,
    nearest_goal,
)
from tank_autonomy.decide.planning.common.config import CP_COST_TOL, MAPS_DIR, TANK_SPEED
from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path

TURN_RATE = 40.0  # 제자리 회전 속도 (°/초, 실측)
ACCEL = 2.3  # 정지 -> 최고속도 가속도 (unit/초², 실측: 0 -> 19.3 약 8.5초)
PIVOT_ETA_DEG = 70.0  # 중간 꺾임이 이보다 크면 '멈춰서 회전 후 다시 가속'으로 계산 (회피 주행 ESC_PIVOT_DEG와 같게)
ETA_TOL = 0.3  # 정답과 도착 시간 차이가 이 이하(초)면 동점으로 인정
PRUNE_FACTOR = 1.1  # 탐색 조기 종료 여유 (다듬은 경로가 칸 경로보다 짧아질 수 있어서)
ZONE_MARGIN = 2.0  # 진지 원 전체가 위험 구역 밖 + 이 여유만큼 떨어져 있어야 후보
KEEP_DEG = 30.0  # 처음 꺾기가 이 이하면 제동하지 않고 속도 유지 (달리면서 조향 가능한 범위)
# 코너 / 진지 앞 감속 규칙 (주행 제어와 도착 시간 계산이 같이 씀)
TICK_SEC = 0.55  # 시뮬레이터 명령 주기 (초): 속도 20이면 한 틱에 11 이동
BRAKE_DECEL = 40.0  # STOP 제동 감속도 (unit/초², 실측: 18.8 -> 0 약 0.5초)
CURVE_FREE_DEG = 25.0  # 꺾임이 이 이하면 속도 제한 없음
CORNER_SPEED = 12.0  # 꺾임 25~70°: 코너에 이 속도 이하로 진입 (시험2: 40° 안팎을 11~12로 통과, 47°를 20으로 들어가다 충돌)
BRAKE_LATENCY = 0.0  # STOP 명령이 먹히기까지 걸리는 시간 (초)
# 실측(시험 3-B/3-C): 속도 19.5~20.2에서 STOP -> 4.5~4.8 가고 멈춤
#   = v² / (2 x 40) 과 거의 같음 -> 지연 0 (예전 0.1은 정지 거리를 2 더 길게 봐서 너무 일찍 섰음)
ARRIVE_SPEED = 6.0  # 진지 앞: 이 속도 이하면 제동 걱정 없음 (한 틱 3.3 이동)
ARRIVE_OVERSHOOT = 3.0  # 진지 앞: 멈추는 지점이 진지 중심을 이 이상 지나칠 것 같으면 지금 제동


@dataclass
class CheckpointChoice:
    """진지 선택 결과"""

    found: bool
    checkpoint: object = None  # 고른 Checkpoint
    index: int = -1  # 진지 목록에서 몇 번째인지
    waypoints: list = field(default_factory=list)
    length: float = 0.0  # 다듬은 경로 길이
    cost: float = math.inf  # A* 비용 (지금은 거리, M3부터 위험 포함)
    eta_sec: float = math.inf  # 도착 예상 시간
    elapsed_ms: float = 0.0  # 판단에 걸린 시간
    message: str = ""
    turn_deg: float = 0.0  # 출발할 때 꺾어야 하는 각도
    keep_speed: bool = False  # True: 제동 없이 속도 유지 / False: 제동 후 회전


# ---------------- 각도 유틸 ----------------
def bearing(a, b):
    """a -> b 방향 (0° = +z, 시계방향)"""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def adiff(target, cur):
    """target - cur 를 -180~180 으로"""
    return (target - cur + 180) % 360 - 180


def _dedupe(wps, min_gap=1.0):
    """너무 가까운 점(1 미만)을 빼서 방향 계산이 튀지 않게"""
    if not wps:
        return []
    pts = [wps[0]]
    for p in wps[1:]:
        if math.dist(pts[-1], p) >= min_gap:
            pts.append(p)
    if len(pts) > 1 and pts[-1] != wps[-1]:
        pts[-1] = wps[-1]  # 마지막 점(진지)은 꼭 유지
    elif len(pts) == 1 and len(wps) > 1:
        pts.append(wps[-1])
    return pts


def first_turn_deg(wps, heading):
    """경로 첫 구간 방향과 지금 차체 방향의 차이 (heading이 없으면 0)"""
    if heading is None or len(wps) < 2:
        return 0.0
    for p in wps[1:]:
        if math.dist(wps[0], p) > 1.0:  # 너무 가까운 점은 건너뜀
            return abs(adiff(bearing(wps[0], p), heading))
    return 0.0


# ---------------- 시간 계산 ----------------
def travel_time(length, speed=TANK_SPEED, accel=ACCEL, v0=0.0):
    """
    속도 v0에서 출발해 accel로 가속(최고 speed)하며 length를 가는 시간
    전차는 가속이 느려서(0 -> 19.3에 약 8.5초) 짧은 거리는 '거리 ÷ 최고속도'보다 훨씬 오래 걸림
    """
    if length <= 0:
        return 0.0
    if not accel or accel <= 0:
        return length / speed
    v0 = min(max(v0, 0.0), speed)
    d_acc = (speed**2 - v0**2) / (2 * accel)  # 최고속도까지 가속하는 동안 가는 거리
    if length <= d_acc:
        return (-v0 + math.sqrt(v0 * v0 + 2 * accel * length)) / accel
    return (speed - v0) / accel + (length - d_acc) / speed


def keeps_speed(turn, v0, keep_deg=KEEP_DEG):
    """처음 꺾기가 작고 이미 달리는 중이면 제동 없이 속도 유지"""
    return v0 > 1.0 and turn <= keep_deg


def corner_limit(bend, pivot_deg=PIVOT_ETA_DEG):
    """꺾임 각도 -> 그 코너 진입 속도 제한 (None: 제한 없음 / 0: 멈춰서 회전)"""
    if bend <= CURVE_FREE_DEG:
        return None
    if bend <= pivot_deg:
        return CORNER_SPEED
    return 0.0


def stop_dist(v, decel=BRAKE_DECEL):
    """지금 STOP하면 멈출 때까지 가는 거리 (반응 지연 + 제동)"""
    return v * BRAKE_LATENCY + v * v / (2 * decel)


def need_brake(v, dist, v_limit, tick=TICK_SEC, decel=BRAKE_DECEL):
    """
    [코너] 지금 STOP해야 하나?  다음 명령은 한 틱 뒤라서,
    '한 틱 동안 가는 거리 + 제한 속도까지 줄이는 제동 거리' 안에 코너가 들어오면 지금 제동
    """
    if v_limit is None or v <= v_limit + 0.5:
        return False
    return dist <= v * tick + (v * v - v_limit * v_limit) / (2 * decel)


def need_brake_arrive(
    v, dist_center, radius, speed=TANK_SPEED, accel=ACCEL, tick=TICK_SEC, decel=BRAKE_DECEL
):
    """
    [진지 앞] 지금 STOP해야 하나?  '한 틱 더 달린 뒤 STOP하면' 진지 중심을
    ARRIVE_OVERSHOOT 넘게 지나쳐 멈출 것 같으면 지금 제동 (최대한 늦게 밟아서 진지 근처에 멈추기)
    """
    if v <= ARRIVE_SPEED:
        return False
    v1 = min(speed, v + accel * tick)
    rem1 = dist_center - (v + v1) / 2 * tick  # 한 틱 더 달린 뒤 남는 거리
    return rem1 - stop_dist(v1, decel) < -min(ARRIVE_OVERSHOOT, radius)


def _drive_to_corner(length, v, v_limit, speed, accel, tick=TICK_SEC, decel=BRAKE_DECEL):
    """한 구간을 주행 제어와 같은 규칙(W로 가속 / need_brake면 STOP)으로 틱 단위 모의 주행 -> (시간, 끝 속도)"""
    s, t = 0.0, 0.0
    for _ in range(2000):
        rem = length - s
        if rem <= 1e-6:
            break
        if need_brake(v, rem, v_limit, tick, decel):
            v_new = max(0.0, v - decel * tick)  # STOP 한 틱 (거의 멈춤)
        else:
            v_new = min(speed, v + accel * tick)  # W 한 틱
        step = (v + v_new) / 2 * tick
        if step >= rem:  # 이번 틱 안에 구간 끝 도착
            t += rem / max((v + v_new) / 2, 0.1)
            v = v_new
            break
        s += step
        t += tick
        v = v_new
    return t, v


def _drive_to_checkpoint(length, v, radius, speed, accel, tick=TICK_SEC, decel=BRAKE_DECEL):
    """마지막 구간: 틱마다 '진지 원 안인지' 확인 (주행 코드의 도착 판정과 같게) -> 도착까지 시간"""
    s, t = 0.0, 0.0
    for _ in range(2000):
        rem = length - s
        if abs(rem) <= radius:
            return t
        if rem < -radius:  # 지나쳐 버림 -> 돌아서 되돌아오는 시간 (거의 안 생김)
            return t + 180.0 / TURN_RATE + travel_time(-rem - radius, speed, accel)
        if need_brake_arrive(v, rem, radius, speed, accel, tick, decel):
            v_new = max(0.0, v - decel * tick)
            step = min(stop_dist(v, decel), (v + v_new) / 2 * tick + v * BRAKE_LATENCY)
        else:
            v_new = min(speed, v + accel * tick)
            step = (v + v_new) / 2 * tick
        s += step
        t += tick
        v = v_new
    return t


def eta_of(
    wps,
    heading,
    speed=TANK_SPEED,
    turn_rate=TURN_RATE,
    accel=ACCEL,
    pivot_deg=PIVOT_ETA_DEG,
    v0=0.0,
    lead=0.0,
    brake_sec=0.0,
    keep_deg=KEEP_DEG,
    arrive_radius=4.0,
):
    """
    '지금'부터 진지 원에 닿을 때까지 도착 시간 (주행 제어와 같은 규칙으로 틱 단위 모의 계산)
      wps[0]은 계획 시작점(제동하면 멈출 예상 지점), lead는 지금 위치 -> 그 점까지 거리
      - 출발: 속도 유지 (처음 꺾기 <= keep_deg, v0 > 1) -> lead를 더해 지금 속도로 이어서
              제동 후 회전 -> max(제동 시간, 처음 꺾기 ÷ 회전속도) 뒤 속도 0에서 출발
      - 구간마다: W로 가속, 다음 코너(진지)가 제동 거리 안이면 STOP (corner_limit / need_brake)
      - 코너가 pivot_deg 초과: 멈춰서 회전 (꺾기 ÷ 회전속도)
      - 마지막 구간: 틱마다 진지 원 안인지 확인, 지나칠 것 같으면 최대한 늦게 STOP (need_brake_arrive)
    반환: (시간, 처음 꺾는 각도, 경로 길이)
    """
    pts = _dedupe(wps)
    turn = first_turn_deg(pts, heading)
    if keeps_speed(turn, v0, keep_deg):
        total, v, extra = 0.0, min(v0, speed), lead
    else:
        total, v, extra = max(brake_sec, turn / turn_rate), 0.0, 0.0
    n = len(pts)
    for i in range(1, n):
        seg = math.dist(pts[i - 1], pts[i]) + (extra if i == 1 else 0.0)
        if i < n - 1:
            bend = abs(adiff(bearing(pts[i], pts[i + 1]), bearing(pts[i - 1], pts[i])))
            lim = corner_limit(bend, pivot_deg)
            t, v = _drive_to_corner(seg, v, lim, speed, accel)
            total += t
            if lim == 0.0:  # 멈춰서 회전 후 0부터
                total += bend / turn_rate
                v = 0.0
        else:
            total += _drive_to_checkpoint(seg, v, arrive_radius, speed, accel)
    return total, turn, path_length(wps)


# ---------------- 공통 ----------------
def usable_checkpoints(grid, checkpoints):
    """진지 반경 안에 지나갈 수 있는 칸이 하나도 없으면(장애물에 덮였으면) 제외"""
    return [cp for cp in checkpoints if cells_in_radius(grid, cp.pos, cp.radius)]


def outside_zones(checkpoints, zones, margin=ZONE_MARGIN):
    """진지 원 전체가 모든 위험 구역 밖(+여유)에 있는 진지만 남김"""
    if not zones:
        return list(checkpoints)
    return [
        cp
        for cp in checkpoints
        if all(math.dist(cp.pos, z.pos) >= z.radius + cp.radius + margin for z in zones)
    ]


def choose_by_straight(pos, checkpoints):
    """자로 잰 직선거리로 가장 가까운 진지 (벽을 무시하므로 틀릴 수 있음 -> 비교용)"""
    if not checkpoints:
        return None
    return min(checkpoints, key=lambda c: math.dist(pos, c.pos) - c.radius)


# ---------------- 길이 기준 (기존) ----------------
def choose_nearest(grid, pos, checkpoints, cost_map=None, speed=TANK_SPEED):
    """
    지금 위치에서 비용(지금은 거리) 기준 가장 가까운 진지
    Dijkstra가 퍼져 나가다 진지 반경에 처음 닿는 순간 멈춤 -> 진지 수와 상관없이 1번 탐색
    """
    cps = usable_checkpoints(grid, checkpoints)
    if not cps:
        return CheckpointChoice(False, message="쓸 수 있는 진지가 없어요")
    r = nearest_goal(grid, pos, [c.pos for c in cps], [c.radius for c in cps], cost_map)
    if not r.found:
        return CheckpointChoice(False, elapsed_ms=r.elapsed_ms, message=r.message)
    cp = cps[r.goal_index]
    wps = smooth_path(grid, r.cells, pos)
    length = path_length(wps)
    return CheckpointChoice(
        True, cp, checkpoints.index(cp), wps, length, r.cost, length / speed, r.elapsed_ms, "ok"
    )


def oracle(grid, pos, checkpoints, cost_map=None):
    """길이 기준 정답 순위: [(Checkpoint, 비용, 경로길이), ...]"""
    rows = []
    for cp in checkpoints:
        r = astar(grid, pos, cp.pos, cost_map, goal_radius=cp.radius)
        if r.found:
            wps = smooth_path(grid, r.cells, pos)
            rows.append((cp, r.cost, path_length(wps)))
        else:
            rows.append((cp, math.inf, math.inf))
    rows.sort(key=lambda row: row[1])
    return rows


def judge(choice, oracle_rows, tol=CP_COST_TOL):
    """길이 기준 판정"""
    if not choice.found:
        return False, f"실패: 진지를 못 고름 ({choice.message})"
    best_cp, best_cost, _ = oracle_rows[0]
    if math.isinf(best_cost):
        return False, "실패: 갈 수 있는 진지가 없음"
    my_cost = next(c for cp, c, _ in oracle_rows if cp.id == choice.checkpoint.id)
    if my_cost - best_cost <= tol:
        return True, f"성공: {choice.checkpoint.id} = 정답 {best_cp.id} (비용 {my_cost:.1f})"
    return False, (
        f"실패: {choice.checkpoint.id}(비용 {my_cost:.1f})를 골랐지만 "
        f"{best_cp.id}(비용 {best_cost:.1f})가 더 가까움"
    )


# ---------------- 시간 기준 ----------------
def choose_fastest(
    grid,
    pos,
    checkpoints,
    heading,
    speed=TANK_SPEED,
    turn_rate=TURN_RATE,
    cost_map=None,
    accel=ACCEL,
    zones=None,
    zone_margin=ZONE_MARGIN,
    v0=0.0,
    lead=0.0,
    brake_sec=0.0,
):
    """
    도착 시간이 가장 짧은 진지 (위험 구역 안 진지는 처음부터 제외)
    pos: 계획 시작점(제동 예측 지점) / v0, lead, brake_sec: eta_of 설명 참고
    Dijkstra를 1번 퍼뜨리면서 진지마다 처음 닿을 때 경로를 만들고 도착 시간 계산
    '이 거리를 지금 속도로 꺾지 않고 가도' 지금까지 가장 빠른 시간보다 오래 걸리면 멈춤
    """
    t0 = time.perf_counter()
    cps = usable_checkpoints(grid, outside_zones(checkpoints, zones, zone_margin))
    if not cps:
        return CheckpointChoice(False, message="위험 구역 밖에 쓸 수 있는 진지가 없어요")
    goal_cells = {}
    for i, cp in enumerate(cps):
        for c in cells_in_radius(grid, cp.pos, cp.radius):
            goal_cells.setdefault(c, i)

    s = grid.to_cell(pos)
    if grid.is_blocked_cell(s):
        return CheckpointChoice(False, message=f"출발점 {pos}이 막힌 칸이에요")

    open_q = [(0.0, s)]
    g_cost = {s: 0.0}
    parent = {}
    reached = set()
    best = None  # (시간, 진지번호, 경로점, 비용, 꺾는각도, 길이)

    while open_q:
        gc, c = heapq.heappop(open_q)
        if gc > g_cost.get(c, math.inf):
            continue
        if best and travel_time(gc / PRUNE_FACTOR, speed, accel, v0) >= best[0]:
            break  # 더 멀리 가도 이 시간보다 빨라질 수 없음
        if c in goal_cells and goal_cells[c] not in reached:
            i = goal_cells[c]
            reached.add(i)
            cells = [c]
            while cells[-1] in parent:
                cells.append(parent[cells[-1]])
            cells.reverse()
            wps = smooth_path(grid, cells, pos)
            eta, turn, length = eta_of(
                wps,
                heading,
                speed,
                turn_rate,
                accel,
                v0=v0,
                lead=lead,
                brake_sec=brake_sec,
                arrive_radius=cps[i].radius,
            )
            if best is None or eta < best[0]:
                best = (eta, i, wps, gc, turn, length)
            if len(reached) == len(cps):
                break
        for dx, dz, step in NEIGHBORS:
            nc = (c[0] + dx, c[1] + dz)
            if grid.is_blocked_cell(nc):
                continue
            if dx != 0 and dz != 0:  # noqa: SIM102
                if grid.is_blocked_cell((c[0] + dx, c[1])) or grid.is_blocked_cell(
                    (c[0], c[1] + dz)
                ):
                    continue
            risk = 0.0 if cost_map is None else float(cost_map[nc])
            ng = gc + step * (1.0 + risk)
            if ng < g_cost.get(nc, math.inf):
                g_cost[nc] = ng
                parent[nc] = c
                heapq.heappush(open_q, (ng, nc))

    elapsed = (time.perf_counter() - t0) * 1000
    if best is None:
        return CheckpointChoice(False, elapsed_ms=elapsed, message="갈 수 있는 진지가 없어요")
    eta, i, wps, cost, turn, length = best
    cp = cps[i]
    return CheckpointChoice(
        True,
        cp,
        checkpoints.index(cp),
        wps,
        length,
        cost,
        eta,
        elapsed,
        "ok",
        turn,
        keeps_speed(turn, v0),
    )


def oracle_eta(
    grid,
    pos,
    checkpoints,
    heading,
    speed=TANK_SPEED,
    turn_rate=TURN_RATE,
    cost_map=None,
    accel=ACCEL,
    zones=None,
    zone_margin=ZONE_MARGIN,
    v0=0.0,
    lead=0.0,
    brake_sec=0.0,
):
    """
    시간 기준 정답 순위: 위험 구역 밖 진지마다 A*를 따로 돌려 도착 시간 계산
    반환: [(Checkpoint, 시간, 꺾는각도, 길이), ...] 빠른 순 (못 가면 시간 inf)
    """
    rows = []
    for cp in outside_zones(checkpoints, zones, zone_margin):
        r = astar(grid, pos, cp.pos, cost_map, goal_radius=cp.radius)
        if r.found:
            wps = smooth_path(grid, r.cells, pos)
            eta, turn, length = eta_of(
                wps,
                heading,
                speed,
                turn_rate,
                accel,
                v0=v0,
                lead=lead,
                brake_sec=brake_sec,
                arrive_radius=cp.radius,
            )
            rows.append((cp, eta, turn, length))
        else:
            rows.append((cp, math.inf, 0.0, math.inf))
    rows.sort(key=lambda row: row[1])
    return rows


def judge_eta(choice, rows, tol=ETA_TOL):
    """시간 기준 판정: 고른 진지가 후보 안에 있고, 도착 시간이 정답(1등)과 tol초 이내면 성공"""
    if not choice.found:
        return False, f"실패: 진지를 못 고름 ({choice.message})"
    if not rows:
        return False, "실패: 위험 구역 밖 진지가 없음"
    best_cp, best_eta, _, _ = rows[0]
    if math.isinf(best_eta):
        return False, "실패: 갈 수 있는 진지가 없음"
    mine = next((r for r in rows if r[0].id == choice.checkpoint.id), None)
    if mine is None:
        return False, f"실패: {choice.checkpoint.id}는 위험 구역 안 진지 (후보가 아님)"
    my_eta = mine[1]
    if my_eta - best_eta <= tol:
        return True, f"성공: {choice.checkpoint.id} = 정답 {best_cp.id} (예상 {my_eta:.1f}초)"
    return False, (
        f"실패: {choice.checkpoint.id}(예상 {my_eta:.1f}초)를 골랐지만 "
        f"{best_cp.id}(예상 {best_eta:.1f}초)가 더 빠름"
    )


# ---------------- 단독 실행 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import load_map

    m = load_map(MAPS_DIR / "test_map_05_checkpoint.json")
    g = build_grid(m)
    pos = (106.0, 55.0)  # 위험 구역 DZ1 진입 예상 지점

    print(f"[M2] 지도 {m.name} / '위험' 신호 위치 {pos}")
    print(
        f"  가속 모델 확인: 10 -> {travel_time(10):.1f}초 / 50 -> {travel_time(50):.1f}초 / "
        f"150 -> {travel_time(150):.1f}초 (최고속도로만 계산하면 {10 / TANK_SPEED:.1f} / "
        f"{50 / TANK_SPEED:.1f} / {150 / TANK_SPEED:.1f}초)"
    )
    ch = choose_nearest(g, pos, m.checkpoints)
    print(f"  길이 기준: {ch.checkpoint.id} / 길이 {ch.length:.1f}")
    out = [c.id for c in m.checkpoints if c not in outside_zones(m.checkpoints, m.danger_zones)]
    print(f"  위험 구역 때문에 제외되는 진지: {out if out else '없음'}")
    print(
        f"  속도 유지 효과: 50을 정지에서 {travel_time(50):.1f}초 / 속도 19에서 {travel_time(50, v0=19):.1f}초"
    )
    for hd in (90.0, 270.0):  # 동쪽으로 달리던 중 / 서쪽으로 달리던 중
        for v in (0.0, 19.0):  # 멈춰 있을 때 / 최고속도로 달리던 중
            kw = {"zones": m.danger_zones, "v0": v, "brake_sec": 1.1 if v > 0 else 0.0}
            fc = choose_fastest(g, pos, m.checkpoints, hd, **kw)
            ok, msg = judge_eta(fc, oracle_eta(g, pos, m.checkpoints, hd, **kw))
            print(
                f"  시간 기준 (차체 {hd:.0f}°, 속도 {v:.0f}): {fc.checkpoint.id} / "
                f"{'속도 유지' if fc.keep_speed else '제동 후 회전'} / 꺾기 {fc.turn_deg:.0f}° / "
                f"길이 {fc.length:.1f} / 예상 {fc.eta_sec:.1f}초 / 판단 {fc.elapsed_ms:.1f} ms / {msg}"
            )
