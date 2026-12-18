# ============================================================
# 셀11: tests/planning/test_astar.py
#  - 정답을 아는 작은 지도(100x100)로 A*·진지 찾기·다듬기를 자동 확인
#  - 계산을 쉽게 하려고 안전 여유(inflate)와 가장자리(edge)는 0으로 둠
#  - 실행: uv run pytest tests/planning
# ============================================================
import math

import pytest

from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle, Checkpoint
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.astar import astar, nearest_goal
from tank_autonomy.decide.planning.common.smoothing import smooth_path, path_length, line_free


def make_map(obstacles=(), start=(10, 50), goal=(90, 50), checkpoints=()):
    """테스트용 100x100 지도 만들기"""
    return MapData(
        name="test",
        map_size=100,
        start=start,
        goal=goal,
        obstacles=list(obstacles),
        checkpoints=list(checkpoints),
    )


def grid_of(m):
    """안전 여유 0, 가장자리 0으로 격자 만들기 (정답 계산을 쉽게)"""
    return build_grid(m, cell=1.0, inflate=0.0, edge=0.0)


# ---------------- 1. 빈 지도: 거의 직선 ----------------
def test_empty_map_straight():
    m = make_map()
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert r.found
    wps = smooth_path(g, r.cells, m.start, m.goal)
    # 장애물이 없으면 다듬은 경로는 출발점-목적지 두 점, 길이는 직선 80
    assert len(wps) == 2
    assert path_length(wps) == pytest.approx(80.0, abs=0.01)


# ---------------- 2. 벽 하나: 돌아가야 함 ----------------
def test_wall_detour():
    wall = Obstacle("wall", 45, 55, 20, 80)  # 가운데 세로 벽 (위아래로 틈 있음)
    m = make_map([wall])
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert r.found
    wps = smooth_path(g, r.cells, m.start, m.goal)
    assert path_length(wps) > 80.0  # 직선보다 길어야 함
    # 다듬은 경로의 모든 구간이 벽을 안 지나야 함
    assert all(line_free(g, wps[i], wps[i + 1]) for i in range(len(wps) - 1))


# ---------------- 3. 완전히 막힘: 경로 없음 ----------------
def test_fully_blocked():
    wall = Obstacle("wall", 45, 55, 0, 100)  # 위아래 끝까지 막힌 벽
    m = make_map([wall])
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert not r.found
    assert "없" in r.message  # "경로가 없어요" 메시지


# ---------------- 4. 출발점이 막힌 칸 ----------------
def test_start_blocked():
    box = Obstacle("box", 5, 15, 45, 55)  # 출발점 (10,50)을 덮는 박스
    m = make_map([box])
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert not r.found
    assert "출발점" in r.message


# ---------------- 5. 모서리 비집기 금지 ----------------
def test_no_corner_cutting():
    # 두 박스가 모서리만 맞닿음: (40~50, 40~50) 과 (50~60, 50~60)
    a = Obstacle("a", 40, 49.9, 40, 49.9)
    b = Obstacle("b", 50, 59.9, 50, 59.9)
    m = make_map(
        [a, b], start=(35, 65), goal=(65, 35)
    )  # 맞닿은 모서리를 대각선으로 가로지르는 방향
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert r.found
    # 경로의 모든 대각선 이동에서 양옆 칸이 둘 다 비어 있어야 함
    for c1, c2 in zip(r.cells, r.cells[1:]):
        dx, dz = c2[0] - c1[0], c2[1] - c1[1]
        if dx != 0 and dz != 0:
            assert not g.is_blocked_cell((c1[0] + dx, c1[1]))
            assert not g.is_blocked_cell((c1[0], c1[1] + dz))


# ---------------- 6. 진지 함정: 직선으론 가깝지만 벽 뒤 ----------------
def test_nearest_checkpoint_trap():
    wall = Obstacle("wall", 40, 45, 0, 95)  # 위쪽에만 틈이 있는 긴 벽
    cp_a = Checkpoint("CP_A", 55, 50, radius=2)  # 직선 35 (벽 너머 -> 실제론 멂)
    cp_b = Checkpoint("CP_B", 10, 5, radius=2)  # 직선 45 (같은 쪽 -> 실제론 가까움)
    m = make_map([wall], start=(20, 50), goal=(90, 50), checkpoints=[cp_a, cp_b])
    g = grid_of(m)

    # 직선거리로 고르면 CP_A
    by_straight = min(m.checkpoints, key=lambda c: math.dist(m.start, c.pos))
    assert by_straight.id == "CP_A"

    # 경로 기준으로 고르면 CP_B 여야 함
    r = nearest_goal(g, m.start, [c.pos for c in m.checkpoints], [c.radius for c in m.checkpoints])
    assert r.found
    assert m.checkpoints[r.goal_index].id == "CP_B"

    # 정답 확인: 진지마다 A*를 따로 돌려서 가장 싼 것과 일치하는지
    costs = [astar(g, m.start, c.pos, goal_radius=c.radius).cost for c in m.checkpoints]
    assert r.goal_index == costs.index(min(costs))


# ---------------- 7. 다듬기: 짧아지고 충돌 없음 ----------------
def test_smoothing_shorter_and_safe():
    obs = [Obstacle("o1", 30, 40, 30, 70), Obstacle("o2", 60, 70, 30, 70)]
    m = make_map(obs, start=(10, 10), goal=(90, 90))
    g = grid_of(m)
    r = astar(g, m.start, m.goal)
    assert r.found
    raw = [g.to_pos(c) for c in r.cells]
    wps = smooth_path(g, r.cells, m.start, m.goal)
    assert len(wps) < len(raw)  # 점 수가 줄어야 함
    assert path_length(wps) <= path_length(raw) + 1e-6  # 길이가 늘면 안 됨
    assert all(line_free(g, wps[i], wps[i + 1]) for i in range(len(wps) - 1))
