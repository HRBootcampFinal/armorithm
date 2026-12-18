# ============================================================
# 셀32: tank_autonomy/decide/planning/m3/hide_spots.py  (숨는 자리 자동 생성: 벽이 없는 맵용)
#  - 왜 필요한가
#      1) M2 진지는 '벽(Wall 2x5)' 앞뒤에만 만들어짐 (wall_checkpoints) -> 근거리 맵엔 벽이 없어서 진지 0개
#      2) 근거리 맵의 엄폐물은 바위(5 x 4)와 나무(약 1.5 x 1.4)
#         -> 적 위치를 알게 된 순간, 장애물마다 '적 반대편'에 숨는 자리 후보를 하나씩 만듦
#      3) 후보 중 실제로 숨을 수 있는지(3점 모두 안 보임)는 셀28 choose_safe가 다시 걸러냄
#         -> 나무처럼 가는 장애물 뒤 후보는 거기서 자연스럽게 빠짐 (좌우 2 점이 삐져나와 보임)
#  - 자리 계산: 장애물 중심 + (적 -> 장애물 방향) × (장애물 반폭 + 부풀림 5 + 여유 3)
#               = M2 벽 진지와 같은 거리 규칙 (벽 두께 대신 그 방향의 반폭)
#  - 빼는 후보: 지도 밖 / 부풀린 장애물 안(막힌 칸) / 다른 후보와 4 미만으로 붙은 것
#  - 단독 실행(자체 점검): python -m tank_autonomy.decide.planning.m3.hide_spots
# ============================================================
import math

from tank_autonomy.decide.planning.common.astar import cells_in_radius
from tank_autonomy.decide.planning.common.config import EDGE_MARGIN, INFLATE
from tank_autonomy.decide.planning.common.map_loader import Checkpoint

HIDE_GAP = 3.0  # 부풀림 바깥으로 더 떨어뜨리는 거리 (M2 CP_GAP과 같음)
HIDE_RADIUS = 4.0  # 도착 판정 반경 (M2 CP_RADIUS와 같음)
MIN_SEP = 4.0  # 후보끼리 이보다 가까우면 하나만 남김


def _box(o):
    """장애물 -> (x_min, x_max, z_min, z_max, 이름)"""
    if isinstance(o, dict):
        return (
            float(o["x_min"]),
            float(o["x_max"]),
            float(o["z_min"]),
            float(o["z_max"]),
            o.get("name", "obs"),
        )
    return float(o.x_min), float(o.x_max), float(o.z_min), float(o.z_max), getattr(o, "name", "obs")


def hide_spots(
    obstacles,
    enemy,
    grid,
    map_size=300.0,
    inflate=INFLATE,
    gap=HIDE_GAP,
    radius=HIDE_RADIUS,
    min_sep=MIN_SEP,
):
    """
    적 위치 기준 숨는 자리 후보 (Checkpoint 리스트, id = H01, H02 ...)
      grid : 우리 격자 (막힌 칸 / 들어갈 수 있는 칸 확인용)
    """
    lo, hi = EDGE_MARGIN + radius, map_size - EDGE_MARGIN - radius
    out = []
    for o in obstacles:
        x0, x1, z0, z1, name = _box(o)
        cx, cz = (x0 + x1) / 2, (z0 + z1) / 2
        dx, dz = cx - enemy[0], cz - enemy[1]
        n = math.hypot(dx, dz)
        if n < 1e-6:
            continue
        ux, uz = dx / n, dz / n  # 적 -> 장애물 방향
        half = abs(ux) * (x1 - x0) / 2 + abs(uz) * (z1 - z0) / 2  # 그 방향으로 장애물 반폭
        d = half + inflate + gap
        x, z = cx + ux * d, cz + uz * d
        if not (lo <= x <= hi and lo <= z <= hi):
            continue
        if grid.is_blocked_cell(grid.to_cell((x, z))):
            continue
        if not cells_in_radius(grid, (x, z), radius):
            continue
        if any(math.dist((x, z), c.pos) < min_sep for c in out):
            continue
        out.append(Checkpoint(f"H{len(out) + 1:02d}", x, z, radius, "cover", f"{name} 뒤"))
    return out


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
    from tank_autonomy.decide.planning.m3.safe_checkpoint import is_hidden

    # 근거리 맵 실측 중 E 바위 줄(7개)과 D 바위 줄(6개), B 나무 2그루
    boxes = [
        (128.4, 133.4, 28.3, 32.3),
        (131.5, 136.5, 30.4, 34.4),
        (136.7, 141.7, 32.5, 36.5),
        (140.2, 145.2, 34.0, 38.0),
        (145.4, 150.4, 32.5, 36.5),
        (149.1, 154.1, 30.4, 34.4),
        (151.0, 156.0, 27.3, 31.3),
        (155.0, 160.0, 93.1, 97.1),
        (152.2, 157.2, 90.3, 94.3),
        (149.6, 154.6, 86.1, 90.1),
        (150.3, 155.3, 80.8, 84.8),
        (151.3, 156.3, 76.4, 80.4),
        (154.2, 159.2, 71.6, 75.6),
        (148.8, 149.8, 78.8, 79.8),
        (152.3, 153.3, 75.8, 76.8),
    ]
    obs = [Obstacle(f"sim_{i:02d}", *b) for i, b in enumerate(boxes)]
    m = MapData("hide_selftest", 300, (120, 10), (120, 250), obs)
    g = build_grid(m)
    enemy, found_at = (180.0, 75.0), (120.0, 25.4)

    spots = hide_spots(obs, enemy, g)
    hidden = [c for c in spots if is_hidden(c, enemy, obs)]
    print(f"1) 후보 {len(spots)}개 / 숨는 자리 {len(hidden)}개")
    for c in spots:
        print(
            f"     {c.id}: ({c.x:6.1f}, {c.z:6.1f})  {'숨음' if c in hidden else '보임'}  {c.note}"
        )
    near = min(hidden, key=lambda c: math.dist(c.pos, found_at))
    print(
        f"2) 적 발견 지점 {found_at}에서 가장 가까운 숨는 자리: {near.id} ({near.x:.1f}, {near.z:.1f}) "
        f"거리 {math.dist(near.pos, found_at):.1f}  <- (123, 23) 근처면 OK"
    )
