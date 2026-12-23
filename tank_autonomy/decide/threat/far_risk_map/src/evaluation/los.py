"""평가용 가시선 (독립 구현). 엔진의 L3(C1.05 가시선)과 코드를 공유하지 않는다.

원시 높이맵에서 직접 쌍선형 보간하고, 두 점 사이를 los_step_m 간격으로 표본 추출해 지형이 시선보다 높으면 막힘.
장애물 상자(/update_obstacle)는 높이가 없어 지나가기만 해도 막힘으로 본다 (EA-01, 설정으로 끌 수 있음).
"""
from __future__ import annotations

import math

import numpy as np


class EvalTerrain:
    def __init__(self, raw: np.ndarray, size_m: float, height_scale_m: float):
        self.h = raw.astype(float) / 32766.0 * height_scale_m
        self.res = raw.shape[0]
        self.size = size_m
        self.step = size_m / (self.res - 1)

    def height(self, x: float, z: float) -> float:
        u = min(max(x / self.step, 0.0), self.res - 1.000001)
        v = min(max(z / self.step, 0.0), self.res - 1.000001)
        j, i = int(u), int(v)
        fu, fv = u - j, v - i
        h = self.h
        return float((h[i, j] * (1 - fu) + h[i, j + 1] * fu) * (1 - fv) + (h[i + 1, j] * (1 - fu) + h[i + 1, j + 1] * fu) * fv)


def _seg_hits_box(x0, z0, x1, z1, box) -> bool:
    """선분이 축 정렬 상자와 만나는지 (Liang–Barsky)."""
    bx0, bx1, bz0, bz1 = box
    t0, t1 = 0.0, 1.0
    dx, dz = x1 - x0, z1 - z0
    for p, q in ((-dx, x0 - bx0), (dx, bx1 - x0), (-dz, z0 - bz0), (dz, bz1 - z0)):
        if p == 0:
            if q < 0:
                return False
        else:
            r = q / p
            if p < 0:
                t0 = max(t0, r)
            else:
                t1 = min(t1, r)
            if t0 > t1:
                return False
    return True


def line_of_sight(ter: EvalTerrain, a: tuple, b: tuple, eye_h: float, target_h: float, step: float,
                  boxes=(), boxes_block=True) -> bool:
    """a=(x, z) 관측자, b=(x, z) 대상. 지면 높이 + eye_h / target_h 사이 직선이 지형·장애물에 막히지 않으면 True."""
    ax, az = a
    bx, bz = b
    ya = ter.height(ax, az) + eye_h
    yb = ter.height(bx, bz) + target_h
    d = math.hypot(bx - ax, bz - az)
    if boxes_block:
        for box in boxes:
            inside_a = box[0] <= ax <= box[1] and box[2] <= az <= box[3]
            inside_b = box[0] <= bx <= box[1] and box[2] <= bz <= box[3]
            if not inside_a and not inside_b and _seg_hits_box(ax, az, bx, bz, box):
                return False
    n = max(int(d / step), 1)
    for k in range(1, n):
        s = k / n
        if ter.height(ax + (bx - ax) * s, az + (bz - az) * s) > ya + (yb - ya) * s:
            return False
    return True
