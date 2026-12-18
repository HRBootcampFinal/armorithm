import math

import pytest

from tank_autonomy.act.maneuver.rear_exposure import (
    FORWARD_SPEED_MPS,
    REVERSE_SPEED_MPS,
    bearing_deg,
    edge_traversal_time_s,
    is_rear_exposed,
    rear_exposure_score,
    should_reverse,
    uncertainty_points,
)

HALF = 41.0
HYST = 5.0
ORIGIN = (0.0, 0.0)
NORTH = (0.0, 100.0)
EAST = (100.0, 0.0)
SOUTH = (0.0, -100.0)


def at_bearing(deg: float, r: float = 100.0) -> tuple[float, float]:
    return (r * math.sin(math.radians(deg)), r * math.cos(math.radians(deg)))


def test_bearing_follows_sim_convention():
    assert bearing_deg(ORIGIN, NORTH) == pytest.approx(0.0)
    assert bearing_deg(ORIGIN, EAST) == pytest.approx(90.0)
    assert bearing_deg(ORIGIN, SOUTH) == pytest.approx(180.0)
    assert bearing_deg(ORIGIN, (-100.0, 0.0)) == pytest.approx(270.0)


@pytest.mark.parametrize(
    ("enemy", "exposed"),
    [(SOUTH, True), (NORTH, False), (EAST, False), ((30.0, -100.0), True)],
)
def test_rear_exposed_only_when_enemy_behind(enemy, exposed):
    assert is_rear_exposed(0.0, ORIGIN, [enemy], HALF) is exposed


def test_measured_rear_boundary():
    assert is_rear_exposed(0.0, ORIGIN, [at_bearing(139.9)], HALF)
    assert not is_rear_exposed(0.0, ORIGIN, [at_bearing(137.7)], HALF)


def test_heading_wraps_around_360():
    assert is_rear_exposed(350.0, ORIGIN, [SOUTH], HALF)
    assert is_rear_exposed(-10.0, ORIGIN, [SOUTH], HALF)


def test_any_uncertain_point_behind_makes_it_exposed():
    points = [EAST, (40.0, -90.0)]
    assert is_rear_exposed(0.0, ORIGIN, points, HALF)


def test_score_is_one_dead_behind_and_zero_outside():
    assert rear_exposure_score(0.0, ORIGIN, [SOUTH], HALF) == pytest.approx(1.0)
    assert rear_exposure_score(0.0, ORIGIN, [EAST], HALF) == 0.0
    assert rear_exposure_score(0.0, ORIGIN, [NORTH], HALF) == 0.0


def reverse(enemy, currently_reversing=False):
    return should_reverse(0.0, ORIGIN, enemy, HALF, HYST, currently_reversing)


def test_reverse_when_retreating_from_enemy():
    assert reverse([SOUTH])


def test_no_reverse_when_forward_is_safe():
    assert not reverse([NORTH])
    assert not reverse([EAST])


def test_no_reverse_when_both_directions_exposed():
    assert not reverse([SOUTH, NORTH])


def test_hysteresis_keeps_reversing_just_outside_rear_sector():
    just_outside = [at_bearing(137.0)]  # 정후방에서 43°: 41° 밖, 41°+5° 안
    assert not reverse(just_outside, currently_reversing=False)
    assert reverse(just_outside, currently_reversing=True)


def test_hysteresis_returns_to_forward_when_clearly_outside():
    clearly_outside = [at_bearing(130.0)]  # 정후방에서 50°
    assert not reverse(clearly_outside, currently_reversing=True)


def test_edge_time_uses_forward_speed_when_rear_hidden():
    t = edge_traversal_time_s(ORIGIN, (0.0, -10.0), [SOUTH], HALF)
    assert t == pytest.approx(10.0 / FORWARD_SPEED_MPS)


def test_edge_time_uses_reverse_speed_when_moving_away_from_enemy():
    t = edge_traversal_time_s(ORIGIN, (0.0, 10.0), [SOUTH], HALF)
    assert t == pytest.approx(10.0 / REVERSE_SPEED_MPS)


def test_uncertainty_points_lie_on_ellipse_axes():
    points = uncertainty_points((10.0, 20.0), ((4.0, 0.0), (0.0, 1.0)), k_sigma=2.0, n=4)
    assert points[0] == (10.0, 20.0)
    xs = sorted(p[0] for p in points[1:])
    zs = sorted(p[1] for p in points[1:])
    assert xs[0] == pytest.approx(6.0) and xs[-1] == pytest.approx(14.0)
    assert zs[0] == pytest.approx(18.0) and zs[-1] == pytest.approx(22.0)


def test_large_sigma_can_turn_side_enemy_into_rear_threat():
    side_enemy = (100.0, 0.0)
    assert not is_rear_exposed(0.0, ORIGIN, [side_enemy], HALF)
    wide = uncertainty_points(side_enemy, ((100.0, 0.0), (0.0, 3600.0)))
    assert is_rear_exposed(0.0, ORIGIN, wide, HALF)


def test_track_mask_marks_rear_only_while_moving_away():
    from tank_autonomy.act.maneuver.rear_exposure import rear_exposed_track_mask

    track = [(0.0, 0.0), (0.0, 2.0), (0.0, 4.0), (0.0, 4.0), (0.0, 2.0)]
    mask = rear_exposed_track_mask(track, SOUTH, HALF)
    # 북쪽으로 달리는 동안(적은 남쪽) 후면 노출, 멈춘 칸은 아님, 적 쪽으로 오는 칸은 아님
    assert mask.tolist() == [True, True, False, False, False]
