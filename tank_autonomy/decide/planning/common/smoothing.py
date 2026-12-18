# ============================================================
# 셀8: tank_autonomy/decide/planning/common/smoothing.py
#  - A* 계단 경로(칸 수백 개) -> 꺾이는 점만 남긴 경로점(몇 개)
#  - 방법: 지금 점에서 '막힘 없이 직선으로 이을 수 있는 가장 먼 점'까지 건너뛰기
#  - 경로 길이, 꺾이는 횟수, 총 회전 각도 계산 (M4 회전 비용 비교용)
#  - 단독 실행: python -m tank_autonomy.decide.planning.common.smoothing
# ============================================================
import math

from tank_autonomy.decide.planning.common.grid_map import XZ, Cell, GridMap


def line_free(grid: GridMap, a: XZ, b: XZ, step_ratio: float = 0.25) -> bool:
    """
    두 좌표 a, b 사이 직선이 막힌 칸을 지나지 않으면 True
    칸 크기의 1/4 간격으로 촘촘히 찍어 보며 검사 (모서리 스치는 것까지 잡기 위해)
    """
    d = math.dist(a, b)
    n = max(1, int(math.ceil(d / (grid.cell * step_ratio))))
    for k in range(n + 1):
        t = k / n
        p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if grid.is_blocked_pos(p):
            return False
    return True


def smooth_path(
    grid: GridMap, cells: list[Cell], start: XZ | None = None, goal: XZ | None = None
) -> list[XZ]:
    """
    칸 리스트 -> 경로점 좌표 리스트
    start, goal을 주면 첫 점/끝 점을 칸 중심 대신 실제 좌표로 사용
    """
    if not cells:
        return []
    pts = [grid.to_pos(c) for c in cells]
    if start is not None:
        pts[0] = tuple(start)
    if goal is not None:
        pts[-1] = tuple(goal)

    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        # 뒤에서부터 보면서 i에서 직선으로 갈 수 있는 가장 먼 점 j 찾기
        j = len(pts) - 1
        while j > i + 1 and not line_free(grid, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def path_length(pts: list[XZ]) -> float:
    """경로점을 순서대로 이은 총 길이"""
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def heading(a: XZ, b: XZ) -> float:
    """a -> b 진행 방향 (도). 0° = +z(북쪽), 시계방향 증가 (시뮬레이터 기준과 같음)"""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def turn_stats(pts: list[XZ], min_turn: float = 1.0) -> tuple[int, float]:
    """
    경로점에서 꺾이는 횟수와 총 회전 각도
    min_turn도 미만으로 꺾이는 건 직진으로 봄
    """
    turns, total = 0, 0.0
    for i in range(1, len(pts) - 1):
        h1, h2 = heading(pts[i - 1], pts[i]), heading(pts[i], pts[i + 1])
        diff = abs((h2 - h1 + 180) % 360 - 180)  # -180~180 범위로 맞춘 각도 차이
        if diff >= min_turn:
            turns += 1
            total += diff
    return turns, total


# ---------------- 단독 실행 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.map_loader import load_map
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.astar import astar

    m = load_map()
    g = build_grid(m)
    r = astar(g, m.start, m.goal)
    if not r.found:
        print("A* 실패:", r.message)
        raise SystemExit

    raw = [g.to_pos(c) for c in r.cells]
    wps = smooth_path(g, r.cells, m.start, m.goal)

    t_raw, a_raw = turn_stats(raw)
    t_wp, a_wp = turn_stats(wps)
    print("[다듬기 전] 칸 경로")
    print(f"  점 {len(raw)}개 / 길이 {path_length(raw):.1f} / 꺾임 {t_raw}번, 총 회전 {a_raw:.0f}°")
    print("[다듬기 후] 경로점")
    print(f"  점 {len(wps)}개 / 길이 {path_length(wps):.1f} / 꺾임 {t_wp}번, 총 회전 {a_wp:.0f}°")
    print(f"  직선 거리 {math.dist(m.start, m.goal):.1f}")
    for i, p in enumerate(wps):
        h = f"  -> 다음 방향 {heading(p, wps[i + 1]):5.1f}°" if i < len(wps) - 1 else ""
        print(f"  WP{i}: ({p[0]:6.1f}, {p[1]:6.1f}){h}")

    # 다듬은 경로가 정말 막힌 칸을 안 지나는지 최종 확인
    ok = all(line_free(g, wps[i], wps[i + 1]) for i in range(len(wps) - 1))
    print("  충돌 검사:", "통과 ✅" if ok else "실패 ❌")
