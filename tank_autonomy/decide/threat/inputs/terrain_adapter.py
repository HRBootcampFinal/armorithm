"""V01 지형·장애물 격자. 인터페이스 형식은 임의 가정 (A-08), 받기 전에는 로컬 대안 (A-09).

가정 형식 terrain.grid/0-assumed
{ "schema": "terrain.grid/0-assumed", "origin": {"x": 0, "z": 0}, "cell_m": 1.0, "nx": 300, "nz": 300,
  "height_m": [[...], ...],   # 행 = z, 열 = x
  "blocked":  [[0/1, ...], ...] }
"""
from __future__ import annotations

from typing import Optional

import numpy as np

from ._check import num
from .model import TerrainGrid

SCHEMA = "terrain.grid/0-assumed"


def parse_grid(body) -> tuple[Optional[TerrainGrid], list]:
    if not isinstance(body, dict):
        return None, ["격자 메시지가 객체가 아님"]
    try:
        o = body["origin"]
        cell, nx, nz = body["cell_m"], body["nx"], body["nz"]
        if not (num(o["x"]) and num(o["z"]) and num(cell) and cell > 0 and isinstance(nx, int) and isinstance(nz, int)
                and nx > 0 and nz > 0):
            return None, ["격자 머리 형식 오류"]
        h = np.asarray(body["height_m"], dtype=float)
        b = np.asarray(body["blocked"], dtype=bool)
    except (KeyError, TypeError, ValueError) as e:
        return None, [f"격자 형식 오류: {e}"]
    if h.shape != (nz, nx) or b.shape != (nz, nx):
        return None, [f"격자 크기 불일치: height {h.shape}, blocked {b.shape}, 기대 {(nz, nx)}"]
    if not np.isfinite(h).all():
        return None, ["height_m에 비유한값"]
    issues = [] if body.get("schema") == SCHEMA else [f"schema가 {SCHEMA}가 아님"]
    return TerrainGrid(float(o["x"]), float(o["z"]), float(cell), nx, nz, h, b, "interface"), issues


def grid_from_local(heightmap_raw: np.ndarray, size_m: float, height_scale_m: float, cell_m: float,
                    boxes: list) -> TerrainGrid:
    """A-09: 추출한 높이맵 + /update_obstacle 상자로 격자를 만든다.

    heightmap_raw: 정사각 원시 높이 (행 = z), 높이 = raw / 32766 × height_scale_m.
    격자 셀 중심의 높이를 쌍선형 보간으로 구하고, 셀 중심이 상자 안이면 blocked.
    """
    res = heightmap_raw.shape[0]
    src_cell = size_m / (res - 1)
    hm = heightmap_raw.astype(float) / 32766.0 * height_scale_m
    n = int(round(size_m / cell_m))
    c = (np.arange(n) + 0.5) * cell_m
    u = np.clip(c / src_cell, 0, res - 1.000001)
    j0 = u.astype(int)
    fu = u - j0
    # 행(z)·열(x) 모두 같은 좌표열
    a = hm[np.ix_(j0, j0)] * (1 - fu)[None, :] + hm[np.ix_(j0, j0 + 1)] * fu[None, :]
    b = hm[np.ix_(j0 + 1, j0)] * (1 - fu)[None, :] + hm[np.ix_(j0 + 1, j0 + 1)] * fu[None, :]
    heights = a * (1 - fu)[:, None] + b * fu[:, None]
    blocked = np.zeros((n, n), dtype=bool)
    for x0, x1, z0, z1 in boxes:
        jj = (c >= x0) & (c <= x1)
        ii = (c >= z0) & (c <= z1)
        blocked[np.ix_(ii, jj)] = True
    return TerrainGrid(0.0, 0.0, cell_m, n, n, heights, blocked, "local",
                       tuple(tuple(float(v) for v in b) for b in boxes))
