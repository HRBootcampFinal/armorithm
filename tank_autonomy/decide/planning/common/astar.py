# ============================================================
# 셀7-1: tank_autonomy/decide/planning/common/astar.py  (어림짐작 버그 수정판)
#  - 8방향 A* (격자 위 최소 비용 경로)
#  - 목적지 1개: astar()            -> M1 출발점 → 목적지
#  - 목적지 여러 개: nearest_goal() -> M2 가장 가까운 진지 찾기 (Dijkstra, 처음 닿는 곳에서 멈춤)
#  - cost_map(칸별 위험 비용)을 받을 수 있게 설계 -> M3·M4에서 사용
#  - 수정: 도착 칸이 많을 때 어림짐작(휴리스틱)이 실제보다 커지던 문제
#          -> 도착 칸들을 감싸는 상자까지의 거리로 어림잡기 (항상 실제 이하 = 최단경로 보장)
#  - 단독 실행: python -m tank_autonomy.decide.planning.common.astar
# ============================================================
import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np

from tank_autonomy.decide.planning.common.config import DIAGONAL_COST, STRAIGHT_COST
from tank_autonomy.decide.planning.common.grid_map import XZ, Cell, GridMap

# 8방향 이웃: (dx, dz, 이동 거리)
NEIGHBORS = [
    (1, 0, STRAIGHT_COST),
    (-1, 0, STRAIGHT_COST),
    (0, 1, STRAIGHT_COST),
    (0, -1, STRAIGHT_COST),
    (1, 1, DIAGONAL_COST),
    (1, -1, DIAGONAL_COST),
    (-1, 1, DIAGONAL_COST),
    (-1, -1, DIAGONAL_COST),
]


@dataclass
class PathResult:
    """탐색 결과"""

    found: bool  # 경로를 찾았는지
    cells: list = field(default_factory=list)  # 칸 번호 리스트 (출발 → 도착)
    cost: float = math.inf  # 총 비용 (거리 + 위험)
    length: float = 0.0  # 순수 이동 거리 (unit)
    goal_index: int = -1  # 여러 목적지 중 몇 번째에 도착했는지
    expanded: int = 0  # 확인한 칸 수 (효율 확인용)
    elapsed_ms: float = 0.0  # 계산 시간 (밀리초)
    message: str = ""


def octile_d(dx: float, dz: float) -> float:
    """8방향 이동 최단 거리 (가로 dx칸, 세로 dz칸, 장애물 무시)"""
    dx, dz = abs(dx), abs(dz)
    return STRAIGHT_COST * (dx + dz) + (DIAGONAL_COST - 2 * STRAIGHT_COST) * min(dx, dz)


def octile(a: Cell, b: Cell) -> float:
    """두 칸 사이 8방향 최단 거리"""
    return octile_d(a[0] - b[0], a[1] - b[1])


def cells_in_radius(grid: GridMap, pos: XZ, radius: float) -> list[Cell]:
    """좌표 pos에서 radius 안에 있는 칸 중 지나갈 수 있는 칸들 (진지 도착 판정용)"""
    cx, cz = grid.to_cell(pos)
    k = math.ceil(radius / grid.cell)
    out = []
    for ix in range(cx - k, cx + k + 1):
        for iz in range(cz - k, cz + k + 1):
            c = (ix, iz)
            if grid.is_blocked_cell(c):
                continue
            if math.dist(grid.to_pos(c), pos) <= radius:
                out.append(c)
    return out


def _search(
    grid: GridMap,
    start: XZ,
    goal_cells: dict[Cell, int],
    cost_map: np.ndarray | None = None,
    use_heuristic: bool = True,
) -> PathResult:
    """
    공통 탐색 엔진
    goal_cells: {칸: 목적지 번호}  여러 칸 / 여러 목적지 가능
    cost_map  : numpy 배열 [ix, iz], 칸에 들어갈 때 이동거리 × (1 + 위험) 비용
    use_heuristic=False 이면 Dijkstra (여러 목적지 중 가장 가까운 곳 찾기)
    """
    t0 = time.perf_counter()
    s = grid.to_cell(start)
    if grid.is_blocked_cell(s):
        return PathResult(False, message=f"출발점 {start}이 막힌 칸이에요")
    if not goal_cells:
        return PathResult(False, message="도착할 수 있는 목적지 칸이 없어요")

    # 어림짐작: 도착 칸들을 모두 감싸는 상자까지의 8방향 거리
    # 도착 칸은 모두 상자 안에 있으므로 이 값은 실제 거리보다 절대 크지 않음 -> 최단경로 보장
    gx = [c[0] for c in goal_cells]
    gz = [c[1] for c in goal_cells]
    bx0, bx1, bz0, bz1 = min(gx), max(gx), min(gz), max(gz)

    def h(c):
        if not use_heuristic:
            return 0.0
        dx = max(bx0 - c[0], 0, c[0] - bx1)
        dz = max(bz0 - c[1], 0, c[1] - bz1)
        return octile_d(dx, dz)

    open_q = [(h(s), 0.0, s)]  # (예상 총비용 f, 지금까지 비용 g, 칸)
    g_cost = {s: 0.0}
    parent = {}
    expanded = 0

    while open_q:
        _f, gc, c = heapq.heappop(open_q)
        if gc > g_cost.get(c, math.inf):  # 더 싼 값으로 이미 처리된 칸
            continue
        expanded += 1

        if c in goal_cells:  # 도착 → 경로 되짚기
            cells = [c]
            while c in parent:
                c = parent[c]
                cells.append(c)
            cells.reverse()
            length = (
                sum(math.dist(cells[i], cells[i + 1]) for i in range(len(cells) - 1)) * grid.cell
            )
            return PathResult(
                True,
                cells,
                gc,
                length,
                goal_cells[cells[-1]],
                expanded,
                (time.perf_counter() - t0) * 1000,
                "ok",
            )

        for dx, dz, step in NEIGHBORS:
            nc = (c[0] + dx, c[1] + dz)
            if grid.is_blocked_cell(nc):
                continue
            # 대각선 이동 시 양옆 칸 중 하나라도 막혀 있으면 금지 (모서리 비집기 방지)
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
                heapq.heappush(open_q, (ng + h(nc), ng, nc))

    return PathResult(
        False,
        expanded=expanded,
        elapsed_ms=(time.perf_counter() - t0) * 1000,
        message="경로가 없어요 (목적지가 막혀 있거나 갈 수 없는 곳)",
    )


def astar(
    grid: GridMap, start: XZ, goal: XZ, cost_map: np.ndarray | None = None, goal_radius: float = 0.0
) -> PathResult:
    """
    출발점 → 목적지 1개
    goal_radius > 0 이면 목적지 반경 안 어느 칸에든 도착하면 성공
    """
    if goal_radius > 0:
        cells = cells_in_radius(grid, goal, goal_radius)
    else:
        gc = grid.to_cell(goal)
        cells = [] if grid.is_blocked_cell(gc) else [gc]
    if not cells:
        return PathResult(False, message=f"목적지 {goal}이 막힌 칸이에요")
    return _search(grid, start, {c: 0 for c in cells}, cost_map, use_heuristic=True)


def nearest_goal(
    grid: GridMap,
    start: XZ,
    goals: list[XZ],
    radii: list[float] | None = None,
    cost_map: np.ndarray | None = None,
) -> PathResult:
    """
    출발점 → 여러 목적지 중 '비용 기준' 가장 가까운 곳 (M2 진지 찾기)
    Dijkstra로 퍼져 나가다가 목적지 칸에 처음 닿는 순간 멈춤 = 그곳이 가장 가까움
    goals: 좌표 리스트, radii: 각 목적지 도착 반경 리스트
    """
    goal_cells = {}
    for i, p in enumerate(goals):
        r = radii[i] if radii else 0.0
        cells = cells_in_radius(grid, p, r) if r > 0 else [grid.to_cell(p)]
        for c in cells:
            if not grid.is_blocked_cell(c) and c not in goal_cells:
                goal_cells[c] = i
    return _search(grid, start, goal_cells, cost_map, use_heuristic=False)


# ---------------- 단독 실행 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import load_map

    m = load_map()
    g = build_grid(m)

    # 1) 출발점 → 목적지
    r = astar(g, m.start, m.goal)
    print("[A*] 출발점 → 목적지")
    if r.found:
        straight = math.dist(m.start, m.goal)
        print(
            f"  경로 칸 수 {len(r.cells)} / 이동 거리 {r.length:.1f} (직선 {straight:.1f}, {r.length / straight:.2f}배)"
        )
        print(f"  확인한 칸 {r.expanded}개 / 계산 시간 {r.elapsed_ms:.1f} ms")
    else:
        print("  실패:", r.message)

    # 2) 출발점 → 가장 가까운 진지
    cps = m.checkpoints
    r2 = nearest_goal(g, m.start, [c.pos for c in cps], [c.radius for c in cps])
    print("\n[Dijkstra] 출발점 → 가장 가까운 진지")
    if r2.found:
        cp = cps[r2.goal_index]
        print(f"  선택: {cp.id} {cp.pos} / 이동 거리 {r2.length:.1f}")
        print(f"  확인한 칸 {r2.expanded}개 / 계산 시간 {r2.elapsed_ms:.1f} ms")
    else:
        print("  실패:", r2.message)
