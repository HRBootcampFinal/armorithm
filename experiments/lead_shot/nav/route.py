"""장애물을 피하는 주행 경로 (A* -> 둥글게 -> 속도 계획)"""
import json

import numpy as np

from nav import drive as d
from nav import prefabs as pf
from nav.astar import astar
from nav.grid_map import build_grid
from nav.map_loader import MapData
from nav.smoothing import smooth_path


def boxes(map_path):
    """.map 파일의 장애물 -> 상자 목록"""
    return [pf.box(o) for o in json.loads(map_path.read_text(encoding="utf-8"))["obstacles"]]


def finish_area(p, r=6.0):
    return {"x": p[0], "z": p[1], "w": 2 * r, "h": 2 * r}


def make_route(B, start, finish, inflate=7.0, round_clear=7.0, speed_cap=0.6):
    grid = build_grid(MapData("arena", 300, start, finish, B), inflate=inflate)
    r = astar(grid, start, finish)
    if not r.found:
        raise ValueError(f"경로 없음: {start} -> {finish} ({r.message})")
    old, d.CLEAR = d.CLEAR, round_clear
    try:
        pts = d._round(d._resample(smooth_path(grid, r.cells, start, finish)), B)
    finally:
        d.CLEAR = old
    s, v = d._speeds(pts)
    v = np.minimum(v, d.V_MAX * speed_cap)
    return d.Route(pts, s, v)
