# ============================================================
# 셀6: tank_autonomy/decide/planning/common/grid_map.py
#  - 맵을 CELL 크기의 칸으로 나누고, 못 지나가는 칸을 표시
#  - 못 지나가는 칸 = 장애물 박스 + 안전 여유(INFLATE) + 맵 가장자리
#  - 좌표 (x, z) <-> 칸 번호 (ix, iz) 변환 담당
#  - 단독 실행: python -m tank_autonomy.decide.planning.common.grid_map
# ============================================================
import math

import numpy as np

from tank_autonomy.decide.planning.common.config import CELL, INFLATE, EDGE_MARGIN, SHIFT_X, SHIFT_Z
from tank_autonomy.decide.planning.common.map_loader import MapData, load_map

Cell = tuple[int, int]  # 칸 번호 (ix, iz)
XZ = tuple[float, float]  # 지도 좌표 (x, z), 단위 m


class GridMap:
    """
    blocked[ix, iz] = True 이면 못 지나가는 칸
    ix: x 방향 칸 번호, iz: z 방향 칸 번호
    """

    def __init__(self, map_size: float, cell: float = CELL) -> None:
        self.map_size = float(map_size)
        self.cell = float(cell)
        self.n = int(math.ceil(self.map_size / self.cell))  # 한 변 칸 수 (300칸)
        self.blocked = np.zeros((self.n, self.n), dtype=bool)

    # ---------------- 좌표 변환 ----------------
    def to_cell(self, pos: XZ) -> Cell:
        """좌표 (x, z) -> 칸 번호 (ix, iz). 맵 끝(300.0)은 마지막 칸으로 처리"""
        ix = min(self.n - 1, max(0, int(math.floor(pos[0] / self.cell))))
        iz = min(self.n - 1, max(0, int(math.floor(pos[1] / self.cell))))
        return ix, iz

    def to_pos(self, c: Cell) -> XZ:
        """칸 번호 (ix, iz) -> 칸 중심 좌표 (x, z)"""
        return (c[0] + 0.5) * self.cell, (c[1] + 0.5) * self.cell

    # ---------------- 검사 ----------------
    def in_bounds(self, c: Cell) -> bool:
        """칸 번호가 격자 안인지"""
        return 0 <= c[0] < self.n and 0 <= c[1] < self.n

    def is_blocked_cell(self, c: Cell) -> bool:
        """칸이 막혔는지 (격자 밖도 막힌 것으로 봄)"""
        return (not self.in_bounds(c)) or bool(self.blocked[c])

    def is_blocked_pos(self, pos: XZ) -> bool:
        """좌표가 막힌 칸에 있는지"""
        return self.is_blocked_cell(self.to_cell(pos))

    # ---------------- 칠하기 ----------------
    def block_box(self, x_min: float, x_max: float, z_min: float, z_max: float) -> None:
        """사각형 영역에 걸치는 칸을 모두 막힘으로 표시 (조금이라도 걸치면 막음 = 보수적)"""
        ix0, iz0 = self.to_cell((max(0.0, x_min), max(0.0, z_min)))
        ix1, iz1 = self.to_cell((min(self.map_size, x_max), min(self.map_size, z_max)))
        self.blocked[ix0 : ix1 + 1, iz0 : iz1 + 1] = True

    def block_edges(self, margin: float) -> None:
        """맵 가장자리 margin 폭을 막음 (전차가 맵 끝에 붙어 다니지 않게)"""
        k = int(math.ceil(margin / self.cell))
        if k <= 0:
            return
        self.blocked[:k, :] = True
        self.blocked[-k:, :] = True
        self.blocked[:, :k] = True
        self.blocked[:, -k:] = True

    # ---------------- 통계 ----------------
    def blocked_ratio(self) -> float:
        return float(self.blocked.mean())


def build_grid(
    map_data: MapData, cell: float = CELL, inflate: float = INFLATE, edge: float = EDGE_MARGIN
) -> GridMap:
    """
    MapData -> GridMap
    장애물마다: 보정(SHIFT) 후 사방으로 inflate만큼 키워서 칠함
    """
    g = GridMap(map_data.map_size, cell)
    for o in map_data.obstacles:
        g.block_box(
            o.x_min + SHIFT_X - inflate,
            o.x_max + SHIFT_X + inflate,
            o.z_min + SHIFT_Z - inflate,
            o.z_max + SHIFT_Z + inflate,
        )
    g.block_edges(edge)
    return g


def check_points(g: GridMap, map_data: MapData) -> list[str]:
    """출발점·목적지·진지가 막힌 칸에 들어가 있는지 확인 (막혀 있으면 A*를 못 돌림)"""
    problems = []
    for name, p in (("출발점", map_data.start), ("목적지", map_data.goal)):
        if g.is_blocked_pos(p):
            problems.append(f"{name} {p}")
    for cp in map_data.checkpoints:
        if g.is_blocked_pos(cp.pos):
            problems.append(f"진지 {cp.id} {cp.pos}")
    return problems


def ascii_preview(g: GridMap, map_data: MapData, step: int = 10) -> str:
    """
    글자로 지도 미리보기 (step 칸마다 한 글자)
    #: 막힘  .: 빈칸  S: 출발  G: 목적지  1~9: 진지 번호
    위쪽이 z가 큰 쪽(북쪽)
    """
    marks = {g.to_cell(map_data.start): "S", g.to_cell(map_data.goal): "G"}
    for i, cp in enumerate(map_data.checkpoints, 1):
        marks[g.to_cell(cp.pos)] = str(i % 10)
    lines = []
    for iz in range(g.n - 1, -1, -step):
        row = ""
        for ix in range(0, g.n, step):
            # 이 글자가 대표하는 step×step 구역 안에 표시할 점이 있으면 우선 표시
            mark = next(
                (
                    m
                    for (cx, cz), m in marks.items()
                    if ix <= cx < ix + step and iz - step < cz <= iz
                ),
                None,
            )
            if mark:
                row += mark
            else:
                block = g.blocked[ix : ix + step, max(0, iz - step + 1) : iz + 1]
                row += "#" if block.mean() > 0.5 else "."
        lines.append(row)
    return "\n".join(lines)


# ---------------- 단독 실행 ----------------
if __name__ == "__main__":
    m = load_map()
    g = build_grid(m)
    print(f"[격자] {g.n} x {g.n} 칸 (1칸 = {g.cell} unit)")
    print(f"  안전 여유 INFLATE = {INFLATE}, 가장자리 = {EDGE_MARGIN}")
    print(
        f"  막힌 칸 {int(g.blocked.sum())}개 / 전체 {g.n * g.n}개 ({g.blocked_ratio() * 100:.1f}%)"
    )

    problems = check_points(g, m)
    if problems:
        print("  ⚠ 막힌 칸에 들어간 점:", ", ".join(problems))
    else:
        print("  출발점·목적지·진지 모두 지나갈 수 있는 칸에 있음 ✅")

    # 좌표 변환 왕복 확인
    test = (30.0, 30.0)
    c = g.to_cell(test)
    print(f"  좌표 변환 확인: {test} -> 칸 {c} -> 칸 중심 {g.to_pos(c)}")

    print("\n[미리보기] (10칸 = 1글자, 위쪽이 북쪽)")
    print(ascii_preview(g, m))
