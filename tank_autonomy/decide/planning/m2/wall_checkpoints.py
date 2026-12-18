# ============================================================
# 셀21-1: tank_autonomy/decide/planning/m2/wall_checkpoints.py  (Wall 2x5 기준)
#  - 시뮬레이터 장애물 중 '벽'(얇고 긴 박스)을 찾아서 진지 후보를 자동으로 만듦
#  - 벽 구분: 얇은 쪽 <= WALL_THIN_MAX 이고 긴 쪽 >= WALL_LONG_MIN
#    (실측: Wall 2x5 = 20 x 0.7, Wall 2x10 = 40 x 0.7, 집 = 8 x 7)
#  - 진지 후보: 벽의 긴 면 양쪽에, 벽 중심선에서 (두께/2 + 안전여유 + GAP) 떨어진 곳
#      벽 길이 < LONG_WALL  -> 면마다 가운데 1개 (벽 하나당 2개)  <- Wall 2x5
#      벽 길이 >= LONG_WALL -> 면마다 25% / 50% / 75% 3개 (벽 하나당 6개)
#  - 벽 자체도 장애물 (전차가 못 지나감). 벽이 아닌 것은 전부 일반 장애물
#  - 단독 실행 (시험 1 배치도 좌표로 확인): python -m tank_autonomy.decide.planning.m2.wall_checkpoints
# ============================================================
from tank_autonomy.decide.planning.common.config import EDGE_MARGIN, INFLATE
from tank_autonomy.decide.planning.common.map_loader import Checkpoint, Obstacle

WALL_THIN_MAX = 2.0  # 이보다 얇으면 벽 후보
WALL_LONG_MIN = 12.0  # 이보다 길면 벽 (집은 8이라 안 걸림)
LONG_WALL = 30.0  # 이보다 긴 벽은 면마다 진지 3개
CP_GAP = 3.0  # 안전 여유 바깥으로 이만큼 더 떨어뜨림
CP_RADIUS = 4.0  # 진지 도착 판정 반경


def is_wall(o):
    """얇고 긴 박스면 벽"""
    w, h = o.x_max - o.x_min, o.z_max - o.z_min
    return min(w, h) <= WALL_THIN_MAX and max(w, h) >= WALL_LONG_MIN


def split_walls(obstacles):
    """장애물 목록 -> (벽 목록, 나머지 목록)"""
    walls = [o for o in obstacles if is_wall(o)]
    others = [o for o in obstacles if not is_wall(o)]
    return walls, others


def _fractions(length):
    """벽 길이에 따라 진지를 놓을 위치 (비율)"""
    return (0.5,) if length < LONG_WALL else (0.25, 0.5, 0.75)


def checkpoints_from_walls(walls, map_size=300.0, inflate=INFLATE, gap=CP_GAP, radius=CP_RADIUS):
    """
    벽마다 긴 면 양쪽에 진지 후보 만들기
    가로벽(x 방향으로 긺): 북(N, z+) / 남(S, z-) 면
    세로벽(z 방향으로 긺): 동(E, x+) / 서(W, x-) 면
    맵 가장자리 밖에 생기는 후보는 버림
    이름 예: W01-N (짧은 벽의 북쪽 면), W02-E2 (긴 벽의 동쪽 면 두 번째)
    """
    cps = []
    lo, hi = EDGE_MARGIN + radius, map_size - EDGE_MARGIN - radius
    for k, wl in enumerate(walls, 1):
        w, h = wl.x_max - wl.x_min, wl.z_max - wl.z_min
        cx, cz = (wl.x_min + wl.x_max) / 2, (wl.z_min + wl.z_max) / 2
        horizontal = w >= h
        length = w if horizontal else h
        d = (h if horizontal else w) / 2 + inflate + gap  # 벽 중심선에서 진지까지 거리
        sides = (("N", 0, +1), ("S", 0, -1)) if horizontal else (("E", +1, 0), ("W", -1, 0))
        fr = _fractions(length)
        for side, sx, sz in sides:
            for i, f in enumerate(fr, 1):
                if horizontal:
                    x, z = wl.x_min + f * w, cz + sz * d
                else:
                    x, z = cx + sx * d, wl.z_min + f * h
                if lo <= x <= hi and lo <= z <= hi:
                    name = f"W{k:02d}-{side}" + (str(i) if len(fr) > 1 else "")
                    cps.append(Checkpoint(name, x, z, radius, "cover", f"{wl.name} {side}면"))
    return cps


# ---------------- 단독 실행: 시험 1 배치도 좌표로 확인 ----------------
if __name__ == "__main__":
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    from experiments.planning.m2.run_checkpoint import drive_until_danger
    from tank_autonomy.decide.planning.common import viz
    from tank_autonomy.decide.planning.common.astar import astar
    from tank_autonomy.decide.planning.common.config import MAPS_DIR
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
    from tank_autonomy.decide.planning.common.map_loader import load_map
    from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path
    from tank_autonomy.decide.planning.m2.checkpoint import (
        choose_by_straight,
        choose_nearest,
        judge,
        oracle,
        usable_checkpoints,
    )

    def house(cx, cz, name):
        """집 8 x 7"""
        return Obstacle(name, cx - 4, cx + 4, cz - 3.5, cz + 3.5)

    def wall(cx, cz, vertical, name):
        """Wall 2x5 = 20 x 0.7 (세로면 0.7 x 20)"""
        if vertical:
            return Obstacle(name, cx - 0.35, cx + 0.35, cz - 10, cz + 10)
        return Obstacle(name, cx - 10, cx + 10, cz - 0.35, cz + 0.35)

    # 시험 1 배치도 (W1~W4 벽, H1~H5 집)
    obstacles = [
        wall(185, 120, True, "W1"),
        wall(130, 105, False, "W2"),
        wall(110, 180, True, "W3"),
        wall(180, 200, False, "W4"),
        house(220, 80, "H1"),
        house(90, 220, "H2"),
        house(230, 200, "H3"),
        house(70, 100, "H4"),
        house(200, 240, "H5"),
    ]

    walls, others = split_walls(obstacles)
    print(f"[벽 구분] 장애물 {len(obstacles)}개 -> 벽 {len(walls)}개 / 일반 장애물 {len(others)}개")

    m = load_map(MAPS_DIR / "test_map_06_random.json")
    m.obstacles = obstacles
    m.checkpoints = checkpoints_from_walls(walls, m.map_size)
    g = build_grid(m)
    usable = usable_checkpoints(g, m.checkpoints)
    print(f"[진지 후보] {len(m.checkpoints)}개 생성 / 들어갈 수 있는 것 {len(usable)}개")
    for c in m.checkpoints:
        print(f"   {c.id}: ({c.x:.1f}, {c.z:.1f})  {c.note}")

    r = astar(g, m.start, m.goal)
    goal_wps = smooth_path(g, r.cells, m.start, m.goal)
    trail, t_sig, p_sig, zone = drive_until_danger(goal_wps, m.danger_zones)
    print(f"[가상 주행] 목적지 경로 {path_length(goal_wps):.1f}")
    if p_sig is None:
        print("   위험 구역을 지나지 않음")
        raise SystemExit
    ch = choose_nearest(g, p_sig, m.checkpoints)
    st = choose_by_straight(p_sig, usable)
    ok, msg = judge(ch, oracle(g, p_sig, m.checkpoints))
    print(f"   {t_sig:.1f}초 위험 구역 진입 at ({p_sig[0]:.1f}, {p_sig[1]:.1f})")
    print(
        f"   ▶ 우리 방법: {ch.checkpoint.id} / 경로 {ch.length:.1f} / 판단 {ch.elapsed_ms:.1f} ms"
    )
    print(f"   ▷ 직선 기준: {st.id}")
    print(f"   판정: {msg}")

    fig, ax = viz.new_figure(f"벽 진지 확인 (시험 1): 후보 {len(usable)}개 → {ch.checkpoint.id}")
    m.checkpoints = usable
    viz.draw_map(ax, m, g)
    for z in m.danger_zones:
        ax.add_patch(
            Circle(z.pos, z.radius, facecolor="#ef4444", alpha=0.18, edgecolor="#dc2626", lw=1.5)
        )
    viz.draw_path(
        ax, goal_wps, color="#93c5fd", label="목적지 경로", lw=1.5, marker=None, style="--"
    )
    viz.draw_path(ax, trail, color="#1d4ed8", label="신호 전까지 주행", lw=2.5, marker=None)
    ax.plot(*p_sig, "X", color="#dc2626", markersize=12, label="위험 신호", zorder=6)
    viz.draw_path(ax, ch.waypoints, color="#f59e0b", label=f"우리 방법 {ch.checkpoint.id}", lw=3)
    ax.legend(loc="lower left", fontsize=7)
    out = viz.save(fig, with_ext(log_base(2, "벽진지확인"), "png"))
    print(f"[저장] logs/M2/{out.name}")
    plt.show()
