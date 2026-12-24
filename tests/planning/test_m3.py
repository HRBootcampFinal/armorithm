# ============================================================
# 셀29: tests/planning/test_m3.py  (M3 자동 검사 9개)
#  - 왜 필요한가
#      1) 셀26~28 자체 점검에서 눈으로 확인한 것을 '자동 검사'로 고정
#         -> 앞으로 M4/M5에서 코드를 고쳐도 pytest 한 번이면 M3가 안 망가졌는지 바로 앎
#      2) M1(7개) + M2(7개)와 같이 돌아서, 전체가 23개 통과해야 다음 단계로 감
#  - 검사 내용
#      시야(셀26)    : 그림자 / 사거리 / 부채꼴 / can_see
#      노출(셀27)    : 노출 비용을 넣으면 노출이 줄고 길이는 조금만 늘어남
#      안전 진지(셀28): 3점 위치 / 숨는 진지 선택 / 정답과 일치 / 숨을 곳 없을 때 처리 / 다듬기가 노출을 안 늘림
#  - 실행: uv run pytest tests/planning
# ============================================================
import math

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
from tank_autonomy.decide.planning.m2.checkpoint import choose_fastest, usable_checkpoints
from tank_autonomy.decide.planning.m2.wall_checkpoints import checkpoints_from_walls, split_walls
from tank_autonomy.decide.planning.m3.los import can_see, is_visible, visibility_map
from tank_autonomy.decide.planning.m3.risk_map import build_exposure, path_exposure
from tank_autonomy.decide.planning.m3.safe_checkpoint import (
    choose_safe,
    hide_points,
    is_hidden,
    judge_safe,
    oracle_safe,
    polyline_exposure,
    smooth_safe,
)

BOX = [{"x_min": 60, "x_max": 70, "z_min": 40, "z_max": 60}]


def _wall(cx, cz, vertical, name):
    if vertical:
        return Obstacle(name, cx - 0.35, cx + 0.35, cz - 10, cz + 10)
    return Obstacle(name, cx - 10, cx + 10, cz - 0.35, cz + 0.35)


def _safe_world():
    """셀28 자체 점검과 같은 지도: 적 (150, 250), 우리 (100, 150) 동쪽 주행"""
    obstacles = [
        _wall(130, 150, False, "WA"),
        _wall(70, 190, True, "WB"),
        _wall(150, 100, False, "WC"),
        Obstacle("H1", 106, 114, 116.5, 123.5),
    ]
    cps = checkpoints_from_walls(split_walls(obstacles)[0])
    m = MapData("t", 300, (100, 150), (280, 20), obstacles, cps)
    return m, build_grid(m), (150.0, 250.0), (100.0, 150.0), 90.0


# ---------------- 시야 (셀26) ----------------
def test_los_shadow_and_range():
    v = visibility_map((50, 50), BOX, rng=100)
    assert is_visible(v, 55, 50)  # 앞: 보임
    assert not is_visible(v, 80, 50)  # 상자 뒤: 그림자
    assert not is_visible(v, 200, 50)  # 사거리 밖
    assert not is_visible(v, 65, 50)  # 장애물 안


def test_los_fov_and_can_see():
    vf = visibility_map((50, 50), [], rng=100, facing=0, half_fov=45)
    assert is_visible(vf, 50, 80) and not is_visible(vf, 80, 50)
    assert can_see((50, 50), (55, 50), BOX) and not can_see((50, 50), (80, 50), BOX)


# ---------------- 노출 (셀27) ----------------
def test_exposure_cost_avoids_visible_cells():
    m = MapData("t", 300, (60, 120), (240, 120), [Obstacle("wall", 120, 180, 180, 185)])
    g = build_grid(m)
    em = build_exposure(g, (150, 250), m.obstacles)
    r0 = astar(g, m.start, m.goal)
    r1 = astar(g, m.start, m.goal, cost_map=em.cost_map)
    e0 = path_exposure(g, r0.cells, em.vis)[0]
    e1 = path_exposure(g, r1.cells, em.vis)[0]
    assert e1 < e0  # 노출이 줄어야 함
    assert r1.length - r0.length < 15  # 길이는 조금만 늘어야 함


# ---------------- 안전 진지 (셀28) ----------------
def test_hide_points_are_perpendicular():
    c, a, b = hide_points((100, 100), (100, 200), spread=2)
    assert c == (100, 100)
    assert math.isclose(math.dist(a, c), 2) and math.isclose(math.dist(b, c), 2)
    assert math.isclose(a[1], 100) and math.isclose(b[1], 100)  # 적이 북쪽 -> 좌우는 x 방향


def test_safe_picks_hidden_while_m2_picks_visible():
    m, g, enemy, pos, hd = _safe_world()
    m2 = choose_fastest(g, pos, m.checkpoints, hd)
    ch = choose_safe(g, pos, m.checkpoints, hd, enemy, m.obstacles)
    assert not is_hidden(m2.checkpoint, enemy, m.obstacles)  # M2는 보이는 진지
    assert ch.found and ch.safe and is_hidden(ch.checkpoint, enemy, m.obstacles)


def test_safe_matches_oracle():
    m, g, enemy, pos, hd = _safe_world()
    em = build_exposure(g, enemy, m.obstacles)
    ch = choose_safe(g, pos, m.checkpoints, hd, enemy, m.obstacles, exposure=em)
    ok, msg = judge_safe(
        ch, oracle_safe(g, pos, m.checkpoints, hd, enemy, m.obstacles, exposure=em)
    )
    assert ok, msg


def test_safe_counts_hidden():
    m, g, enemy, pos, hd = _safe_world()
    ch = choose_safe(g, pos, m.checkpoints, hd, enemy, m.obstacles)
    assert ch.n_total == len(usable_checkpoints(g, m.checkpoints))
    assert ch.n_hidden == 3


def test_no_hidden_falls_back():
    """사거리를 지도 전체(400)로, 좌우 점을 벽보다 넓게(30) 잡으면 숨는 진지가 없음
    -> 그래도 진지는 고르고 safe=False"""
    m, g, enemy, pos, hd = _safe_world()
    ch = choose_safe(g, pos, m.checkpoints, hd, enemy, m.obstacles, rng=400, spread=30)
    assert ch.found and not ch.safe and ch.n_hidden == 0


def test_smooth_safe_does_not_add_exposure():
    m = MapData("t", 300, (60, 120), (240, 120), [Obstacle("wall", 120, 180, 180, 185)])
    g = build_grid(m)
    em = build_exposure(g, (150, 250), m.obstacles)
    r1 = astar(g, m.start, m.goal, cost_map=em.cost_map)
    raw = [g.to_pos(c) for c in r1.cells]
    raw[0] = m.start
    wps = smooth_safe(g, r1.cells, m.start, em.vis)
    assert len(wps) < len(raw)  # 실제로 다듬어짐
    assert polyline_exposure(g, em.vis, wps) <= polyline_exposure(g, em.vis, raw) + 1.0
