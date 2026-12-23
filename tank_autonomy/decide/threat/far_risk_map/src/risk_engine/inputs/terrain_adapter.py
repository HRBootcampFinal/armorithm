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


THIN_BOX_FILL_RULES = ("axis_min_one_cell",)


def _thin_axis_fill(c, lo, hi, cell_m, extent_m):
    """v0.7.7 얇은 축 보완. 칸 중심 규칙으로 그 축의 칸이 0개인 상자에 한 칸을 고른다.
    맵 안 구간 [max(lo, 0), min(hi, extent)]의 길이가 0보다 커야 한다 (맵 밖·두께 0은 보완하지 않음).
    고르는 칸 = 그 구간 중점이 든 칸 (= 상자와 겹치는 길이가 가장 긴 칸). 중점이 칸 경계에 정확히 놓이면
    Terrain.idx와 같은 floor 규칙으로 +쪽 칸. 반환 (선택 마스크 또는 None, 사유)."""
    a, b = max(lo, 0.0), min(hi, extent_m)
    if b <= a:
        return None, "outside" if (hi < 0.0 or lo > extent_m) else ("zero_extent" if hi <= lo else "edge_contact")
    k = min(len(c) - 1, max(0, int(np.floor((a + b) / 2.0 / cell_m))))
    sel = np.zeros(len(c), bool)
    sel[k] = True
    return sel, "filled"


def grid_from_local(heightmap_raw: np.ndarray, size_m: float, height_scale_m: float, cell_m: float,
                    boxes: list, thin_fill=None) -> TerrainGrid:
    """A-09: 추출한 높이맵 + /update_obstacle 상자로 격자를 만든다.

    heightmap_raw: 정사각 원시 높이 (행 = z), 높이 = raw / 32766 × height_scale_m.
    격자 셀 중심의 높이를 쌍선형 보간으로 구하고, 셀 중심이 상자 안이면 blocked.
    thin_fill (v0.7.7, 설정 terrain_local.thin_box_fill):
      None                 v0.7.6 이하 그대로 (칸 중심 규칙만). 0.7 m 벽처럼 칸 중심 사이에 놓인 상자는 칸이 0개가 될 수 있다.
      "axis_min_one_cell"  칸 중심 규칙은 그대로 두고, 맵 안에 양의 길이가 있는데 칸이 0개인 축만 한 칸으로 보완한다
                           (다른 축은 칸 중심 규칙 그대로 → 20 × 0.7 m 벽은 길이 방향 20칸이 유지됨). 모든 상자를 팽창시키지 않는다.
    원본 상자(boxes)·높이·맵 식별용 상자 중심은 바꾸지 않는다. 보완 기록은 TerrainGrid.fill_info.
    """
    if thin_fill not in (None,) + THIN_BOX_FILL_RULES:
        raise ValueError(f"thin_fill 모름: {thin_fill!r} (가능: None, {', '.join(THIN_BOX_FILL_RULES)})")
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
    extent = n * cell_m
    info = None if thin_fill is None else {"rule": thin_fill, "boxes_supplemented": 0, "axis_supplemented": {"x": 0, "z": 0},
                                           "standalone_cells_added": 0, "net_cells_added": 0, "skipped": {},
                                           "supplemented": []}
    legacy = np.zeros((n, n), dtype=bool) if thin_fill is not None else None
    for k, (x0, x1, z0, z1) in enumerate(boxes):
        jj = (c >= x0) & (c <= x1)
        ii = (c >= z0) & (c <= z1)
        if thin_fill is not None:
            legacy[np.ix_(ii, jj)] = True
            before = int(jj.sum() * ii.sum())
            axes = []
            for ax, sel, lo, hi in (("x", jj, x0, x1), ("z", ii, z0, z1)):
                if sel.any():
                    continue
                pick, why = _thin_axis_fill(c, lo, hi, cell_m, extent)
                if pick is None:
                    info["skipped"][why] = info["skipped"].get(why, 0) + 1
                    axes = None
                    break
                axes.append((ax, pick))
            if axes:
                for ax, pick in axes:
                    if ax == "x":
                        jj = pick
                    else:
                        ii = pick
                    info["axis_supplemented"][ax] += 1
                info["boxes_supplemented"] += 1
                after = int(jj.sum() * ii.sum())
                info["standalone_cells_added"] += after - before
                info["supplemented"].append({"index": k, "axes": [ax for ax, _ in axes], "cells": after})
        blocked[np.ix_(ii, jj)] = True
    if info is not None:
        info["net_cells_added"] = int(blocked.sum() - legacy.sum())
    return TerrainGrid(0.0, 0.0, cell_m, n, n, heights, blocked, "local",
                       tuple(tuple(float(v) for v in b) for b in boxes), info)
