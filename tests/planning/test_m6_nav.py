"""M6 라이다 주행 판단 검사 (맵 데이터·시뮬레이터 없이). 가짜 장애물 상자와 가짜 라이다 칸 지도로 확인"""

import pytest

pytest.importorskip("scipy")

import numpy as np

from tank_autonomy.decide.planning.common.map_loader import Obstacle
from tank_autonomy.decide.planning.m6 import nav

WALL = [Obstacle("wall", 140.0, 160.0, 100.0, 200.0)]  # 길 한가운데 세로 벽 (x 140~160, z 100~200)


def test_route_goes_around_obstacle() -> None:
    field = nav.Field(WALL)
    plan = nav.make_route((50.0, 150.0), (250.0, 150.0), WALL, field)
    assert plan is not None
    assert field(plan.route.pts).min() >= nav.CLEAR - 0.5  # 다듬은 경로가 장애물과 거리를 지킴


def test_replan_keeps_straight_start_along_heading() -> None:
    """다시 찍은 길은 지금 자리 -> lead 점까지 차체 방향 그대로 곧게 감 (좌우 흔들림 방지)"""
    field = nav.Field(WALL)
    pos, heading_deg, v_mps = (60.0, 150.0), 90.0, 18.0  # +x 방향으로 18 m/s
    lead = nav.lead_point(pos, heading_deg, v_mps, field)
    assert lead is not None and lead[0] > pos[0] + 10.0
    plan = nav.make_route(pos, (250.0, 150.0), WALL, field, lead=lead)
    pts = plan.route.pts
    first = pts[pts[:, 0] < lead[0] - 12.0]  # 이음매(앞뒤 12 m)만 다듬고 그 앞은 직선 그대로
    assert len(first) >= 3
    assert np.abs(first[:, 1] - pos[1]).max() < 0.3  # z 가 거의 그대로 = 차체 방향 그대로


def test_free_ahead_stops_at_unknown_and_obstacle_cells() -> None:
    """'본 칸만 비어 있다': 미확인(0)·장애물(2) 칸 앞까지만 믿음"""
    plan = nav.make_route((20.0, 150.0), (280.0, 150.0), [], nav.Field([]))
    route = plan.route
    grid = np.zeros((300, 300), np.uint8)  # [iz][ix]
    grid[140:161, 0:60] = 1  # x 60 m 까지만 확인된 빈 곳
    assert nav.free_ahead(route, 0, grid) == pytest.approx(38.0, abs=2.0)
    assert nav.free_ahead.why == "미확인 칸"
    grid[140:161, 0:300] = 1
    grid[150, 50] = 2  # x 50 m 에 장애물 칸
    assert nav.free_ahead(route, 0, grid) == pytest.approx(28.0, abs=2.0)
    assert nav.free_ahead.why == "장애물"
    grid[150, 50] = 1
    assert nav.free_ahead(route, 0, grid) == nav.SEE_MAX  # 다 확인됨 -> 인식 거리 끝까지


def test_safe_speed_grows_with_confirmed_distance() -> None:
    assert nav.safe_speed(10.0) == nav.V_SAFE_MIN
    assert nav.safe_speed(35.0) < nav.safe_speed(50.0)
