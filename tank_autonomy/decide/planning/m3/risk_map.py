# ============================================================
# 셀27: tank_autonomy/decide/planning/m3/risk_map.py  (M3-2 노출 비용 지도)
#  - 왜 필요한가
#      1) 지금 A*는 '거리'만 봄 -> 적에게 보이는 칸을 '비싸게' 만들어서
#         A*가 스스로 그림자(안 보이는 칸)로 돌아가게 함
#      2) 보이는 칸을 '막지' 않고 '비싸게'만 하는 이유:
#         막으면 진지까지 길이 아예 없어질 수 있음 -> 비싸게 하면
#         "조금 돌아가기 vs 잠깐 노출"을 A*가 직접 비교함
#      3) 경로의 노출 거리 / 노출 시간을 계산 -> M3-3 안전 진지 점수(도착 + 노출 시간)의 재료
#  - astar.py와 연결: cost_map[ix, iz] = 위험(risk), 그 칸 이동 비용 = 거리 × (1 + risk)
#      -> 노출 배수 EXPOSURE_FACTOR = 5 이면 보이는 칸 risk = 4 (거리 × 5)
#  - 시야 계산(셀26)은 격자 칸 중심(grid.to_pos)에서 직접 함 -> grid 칸 크기가 바뀌어도 맞음
#  - 단독 실행(자체 점검): python -m tank_autonomy.decide.planning.m3.risk_map
# ============================================================
import itertools
import math
import time
from dataclasses import dataclass

import numpy as np

from tank_autonomy.decide.planning.common.config import MAP_SIZE, TANK_SPEED
from tank_autonomy.decide.planning.m3.los import ENEMY_RANGE, _bearing, _blocked, _box

EXPOSURE_FACTOR = 5.0  # 보이는 칸 이동 비용 배수 (처음 값, 시험하면서 조정)


@dataclass
class ExposureMap:
    """노출 지도 묶음"""

    vis: np.ndarray  # [ix, iz] True = 적에게 보이는 칸
    cost_map: np.ndarray  # [ix, iz] A*에 넣는 위험값 (보이면 FACTOR-1, 아니면 0)
    enemy: tuple  # 계산에 쓴 적 위치
    factor: float
    elapsed_ms: float

    def summary(self):
        return (
            f"적 {self.enemy} / 보이는 칸 {int(self.vis.sum())}개 / "
            f"노출 배수 {self.factor:g} / 계산 {self.elapsed_ms:.0f} ms"
        )


def _cell_centers(grid):
    """격자 칸 중심 좌표 (grid.to_pos 기준이라 grid_map의 규칙을 그대로 따름)"""
    n = math.ceil(MAP_SIZE / grid.cell)
    xs = np.array([grid.to_pos((i, 0))[0] for i in range(n)])
    zs = np.array([grid.to_pos((0, j))[1] for j in range(n)])
    return np.meshgrid(xs, zs, indexing="ij")  # PX[ix, iz], PZ[ix, iz]


def build_exposure(
    grid, enemy, obstacles, rng=ENEMY_RANGE, factor=EXPOSURE_FACTOR, facing=None, half_fov=None
):
    """
    적 위치 -> 노출 지도 (시야 + A*용 비용)
      obstacles : 원래 크기 장애물 (MapData.obstacles 그대로)
      facing, half_fov : 포신 부채꼴 (M4/M5에서 사용, 지금은 None)
    """
    t0 = time.perf_counter()
    ex, ez = float(enemy[0]), float(enemy[1])
    PX, PZ = _cell_centers(grid)

    cand = (PX - ex) ** 2 + (PZ - ez) ** 2 <= rng * rng  # 1) 사거리 안
    if facing is not None and half_fov is not None:  # 2) (선택) 포신 부채꼴
        diff = (_bearing(ex, ez, PX, PZ) - facing + 180) % 360 - 180
        cand &= np.abs(diff) <= half_fov
    vis = np.zeros(PX.shape, dtype=bool)
    idx = np.nonzero(cand)
    vis[idx] = ~_blocked(ex, ez, PX[idx], PZ[idx], [_box(o) for o in obstacles])  # 3) 안 막힘

    cost_map = np.where(vis, factor - 1.0, 0.0)
    return ExposureMap(vis, cost_map, (ex, ez), factor, (time.perf_counter() - t0) * 1000)


def path_exposure(grid, cells, vis, speed=TANK_SPEED):
    """
    경로(칸 리스트)가 적에게 보이는 거리와 시간
      반환: (노출 거리, 노출 시간 초, 노출 비율 0~1)
      - 칸 하나 이동할 때 '도착하는 칸'이 보이면 그 이동 거리를 노출로 셈
      - 시간 = 거리 / 속도 (단순 계산, M3-3에서 실제 속도 시뮬레이션과 합칠 예정)
    """
    if not cells or len(cells) < 2:
        return 0.0, 0.0, 0.0
    total = exposed = 0.0
    for a, b in itertools.pairwise(cells):
        d = math.dist(a, b) * grid.cell
        total += d
        if vis[b]:
            exposed += d
    return exposed, exposed / speed, (exposed / total if total > 0 else 0.0)


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.astar import astar
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle

    # 시험 지도: 적 (150, 250), 적 앞에 벽 (x 120~180, z 180~185)
    #  -> 벽 아래쪽에 '그림자'가 생김. 출발 (60,120) -> 목적지 (240,120)
    #  -> 직선으로 가면 양 끝 쪽이 보이고, 조금 아래로 내려가면 사거리 밖 + 그림자라 안 보임
    m = MapData(
        name="m3_risk_selftest",
        map_size=300,
        start=(60, 120),
        goal=(240, 120),
        obstacles=[Obstacle("wall", 120, 180, 180, 185)],
    )
    g = build_grid(m)
    enemy = (150, 250)

    em = build_exposure(g, enemy, m.obstacles)
    print("1) 노출 지도  :", em.summary())

    r0 = astar(g, m.start, m.goal)  # 거리만
    r1 = astar(g, m.start, m.goal, cost_map=em.cost_map)  # 거리 + 노출
    for name, r in (("2) 거리만    ", r0), ("3) 거리+노출 ", r1)):
        e_len, e_sec, e_ratio = path_exposure(g, r.cells, em.vis)
        print(
            f"{name}: 길이 {r.length:6.1f} / 노출 거리 {e_len:5.1f} ({e_ratio * 100:4.1f}%) / "
            f"노출 시간 {e_sec:4.1f}초 / 계산 {r.elapsed_ms:.0f} ms"
        )

    e0 = path_exposure(g, r0.cells, em.vis)[0]
    e1 = path_exposure(g, r1.cells, em.vis)[0]
    print(
        f"4) 판정       : 노출 {e0:.1f} -> {e1:.1f} (줄어야 OK) / "
        f"길이 +{r1.length - r0.length:.1f} (조금만 늘어야 OK)"
    )
