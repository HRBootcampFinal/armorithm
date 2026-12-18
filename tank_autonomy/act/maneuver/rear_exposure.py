"""후면 노출 판정 (SRS-1-MAN-002).

좌표와 각도는 SDD D-05를 따른다: 월드 x·z가 수평면(m), 방위는 +z 기준 시계 방향(°).
후면 각도 범위(TBD-06)는 설정 `maneuver.rear_half_angle_deg`에서 받아 넘긴다.
"""

import math
from collections.abc import Sequence

import numpy as np

XZ = tuple[float, float]

FORWARD_SPEED_MPS = 19.4
REVERSE_SPEED_MPS = 8.35


def bearing_deg(from_xz: XZ, to_xz: XZ) -> float:
    """from에서 to를 보는 방위. +z가 0°, 시계 방향, [0, 360)."""
    dx = to_xz[0] - from_xz[0]
    dz = to_xz[1] - from_xz[1]
    return math.degrees(math.atan2(dx, dz)) % 360.0


def angle_diff_deg(a_deg: float, b_deg: float) -> float:
    """a - b를 [-180, 180)으로 감싼 값."""
    return (a_deg - b_deg + 180.0) % 360.0 - 180.0


def rear_offset_deg(heading_deg: float, own_xz: XZ, enemy_xz: XZ) -> float:
    """차체 정후방과 적 방향 사이의 각(0~180°). 0이면 적이 정확히 뒤에 있다."""
    rear_deg = heading_deg + 180.0
    return abs(angle_diff_deg(bearing_deg(own_xz, enemy_xz), rear_deg))


def is_rear_exposed(
    heading_deg: float,
    own_xz: XZ,
    enemy_points: Sequence[XZ],
    rear_half_angle_deg: float,
) -> bool:
    """적 후보 위치 중 하나라도 후면 범위(정후방 ± rear_half_angle_deg) 안에 있으면 True."""
    return any(rear_offset_deg(heading_deg, own_xz, p) <= rear_half_angle_deg for p in enemy_points)


def rear_exposure_score(
    heading_deg: float,
    own_xz: XZ,
    enemy_points: Sequence[XZ],
    rear_half_angle_deg: float,
) -> float:
    """후면 노출 정도 0~1. 정후방이면 1, 후면 범위 경계에서 0, 범위 밖이면 0.

    후보 위치 가운데 가장 나쁜 값을 쓴다.
    """
    worst = 0.0
    for p in enemy_points:
        offset = rear_offset_deg(heading_deg, own_xz, p)
        worst = max(worst, 1.0 - offset / rear_half_angle_deg)
    return worst


def should_reverse(
    path_heading_deg: float,
    own_xz: XZ,
    enemy_points: Sequence[XZ],
    rear_half_angle_deg: float,
    hysteresis_deg: float,
    currently_reversing: bool,
) -> bool:
    """경유점 추종 때 후진으로 따라가야 하는지.

    전진하면(차체 방향 = 경로 방향) 후면이 노출되고, 후진하면(차체 방향 = 경로 반대) 노출되지
    않을 때 True다. 둘 다 노출되면 더 빨리 벗어나는 전진을 고른다.
    후진 중에는 적이 후면 범위에서 hysteresis_deg만큼 더 벗어나야 전진으로 돌아간다.
    면별 피해(전면 5, 후면 20)가 속도 차(전진 19.4, 후진 8.35 m/s)보다 커서
    후면이 보이는 구간은 길이와 상관없이 후진이 피해가 작다(SRS 부록 A 실측).
    """
    enter_deg = rear_half_angle_deg + (hysteresis_deg if currently_reversing else 0.0)
    if not is_rear_exposed(path_heading_deg, own_xz, enemy_points, enter_deg):
        return False
    return not is_rear_exposed(path_heading_deg + 180.0, own_xz, enemy_points, rear_half_angle_deg)


def edge_traversal_time_s(
    from_xz: XZ,
    to_xz: XZ,
    enemy_points: Sequence[XZ],
    rear_half_angle_deg: float,
) -> float:
    """A* 간선(from → to)을 지나는 최단 시간. 후진해야 하는 간선은 후진 속도로 잰다.

    차체 방향은 간선 방향으로 보고, 간선 중점에서 적을 본다. 추종기와 같은 판정을 쓴다.
    """
    mid = ((from_xz[0] + to_xz[0]) / 2.0, (from_xz[1] + to_xz[1]) / 2.0)
    reverses = should_reverse(
        bearing_deg(from_xz, to_xz), mid, enemy_points, rear_half_angle_deg, 0.0, False
    )
    speed = REVERSE_SPEED_MPS if reverses else FORWARD_SPEED_MPS
    return math.dist(from_xz, to_xz) / speed


def rear_exposed_track_mask(
    track_xz: Sequence[XZ],
    enemy_xz: XZ,
    rear_half_angle_deg: float,
    min_step_m: float = 0.05,
) -> np.ndarray:
    """전진 주행 자취의 각 점에서 후면이 적에게 향하는지. 차체 방향은 다음 점으로 가는 방향.

    마지막 점은 직전 구간의 방향을 쓴다. min_step_m보다 덜 움직인 점은 서 있는 것으로 보고 False다.
    """
    p = np.asarray(track_xz, float)
    step = np.diff(p, axis=0)
    step = np.vstack([step, step[-1:]])
    moving = np.hypot(step[:, 0], step[:, 1]) >= min_step_m
    heading = np.degrees(np.arctan2(step[:, 0], step[:, 1]))
    to_enemy = np.degrees(np.arctan2(enemy_xz[0] - p[:, 0], enemy_xz[1] - p[:, 1]))
    offset = np.abs((to_enemy - (heading + 180.0) + 180.0) % 360.0 - 180.0)
    return moving & (offset <= rear_half_angle_deg)


def uncertainty_points(
    mean_xz: XZ,
    cov_xz: tuple[tuple[float, float], tuple[float, float]],
    k_sigma: float = 2.0,
    n: int = 8,
) -> list[XZ]:
    """적 위치 추정(평균, 2×2 공분산)에서 k-σ 타원 위의 점 n개와 평균을 돌려준다."""
    (sxx, sxz), (_, szz) = cov_xz
    half_trace = (sxx + szz) / 2.0
    root = math.sqrt(max(((sxx - szz) / 2.0) ** 2 + sxz**2, 0.0))
    l1 = max(half_trace + root, 0.0)
    l2 = max(half_trace - root, 0.0)
    theta = 0.5 * math.atan2(2.0 * sxz, sxx - szz)
    a = k_sigma * math.sqrt(l1)
    b = k_sigma * math.sqrt(l2)
    c, s = math.cos(theta), math.sin(theta)
    points = [mean_xz]
    for i in range(n):
        t = 2.0 * math.pi * i / n
        u, v = a * math.cos(t), b * math.sin(t)
        points.append((mean_xz[0] + c * u - s * v, mean_xz[1] + s * u + c * v))
    return points
