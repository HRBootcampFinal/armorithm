"""엔진 쪽 가시선 (평가용 src/evaluation/los.py와 코드를 공유하지 않는 독립 구현).

방식: 사수 위치에서 방사형으로 광선을 쏘아(radial sweep viewshed) 광선마다 거리 순으로
  지형 꼭대기의 올려본 기울기 (h(r) − 눈높이) / r 의 누적 최댓값을 구한다.
  표적(그 지점 지형 + 표적 높이)의 기울기가 그 앞까지의 누적 최댓값 이상이면 보인다.
  장애물 칸을 한 번이라도 지나면 그 뒤는 보이지 않는다 (상자 높이 정보가 없어 완전 차폐로 본다, A-17).
격자 칸은 가장 가까운 광선·표본에 대응시킨다.
  광선 간격 = 칸 크기 / 사거리 (사거리 끝에서 광선 사이가 한 칸) → 오차는 칸 하나 이내.
"""
from __future__ import annotations

import math

import numpy as np


def shift_blocked_x(blocked: np.ndarray, cells: int) -> np.ndarray:
    """장애물 칸을 +x 방향으로 cells칸 옮긴다 (열 = x). 맵 밖으로 나간 부분은 버린다."""
    if cells == 0:
        return blocked
    out = np.zeros_like(blocked)
    if cells > 0:
        out[:, cells:] = blocked[:, :-cells]
    else:
        out[:, :cells] = blocked[:, -cells:]
    return out


class Terrain:
    """지형 격자 조회 (칸 중심 기준 최근접)."""

    def __init__(self, heights, blocked, origin_x, origin_z, cell_m):
        self.h = np.asarray(heights, float)
        self.b = np.asarray(blocked, bool)
        self.ox, self.oz, self.c = float(origin_x), float(origin_z), float(cell_m)
        self.nz, self.nx = self.h.shape

    def idx(self, x, z):
        j = np.floor((np.asarray(x) - self.ox) / self.c).astype(int)
        i = np.floor((np.asarray(z) - self.oz) / self.c).astype(int)
        inside = (i >= 0) & (i < self.nz) & (j >= 0) & (j < self.nx)
        return np.clip(i, 0, self.nz - 1), np.clip(j, 0, self.nx - 1), inside

    def height(self, x, z):
        i, j, inside = self.idx(x, z)
        return np.where(inside, self.h[i, j], np.nan)

    def max_slope_deg(self, x, z, radius_m) -> float:
        """O1 (v0.7.5 이하 동작, 그대로 둠). 실제 집계 영역은 '반경 radius_m 원'이 아니다:
        r = round(radius_m / 칸) (최소 1)일 때 점이 든 칸 (i, j)를 중심으로 행·열 [i−r−1, i+r+1]의 (2r+3)×(2r+3) 정사각형
        (1 m 칸·r 4면 11 × 11 m, 모서리까지 중심에서 약 7.1 m)을 자르고, np.gradient(안쪽 중앙차분, 가장자리 한쪽 차분)의
        기울기 크기 최댓값을 그 정사각형 전체(여유 칸 포함)에서 잡는다. 맵 경계에서는 정사각형이 잘린 채로 계산한다."""
        i, j, inside = self.idx(x, z)
        if not bool(inside):
            return float("nan")
        r = max(1, int(round(radius_m / self.c)))
        sub = self.h[max(0, i - r - 1):i + r + 2, max(0, j - r - 1):j + r + 2]
        gz, gx = np.gradient(sub, self.c)
        return float(np.degrees(np.arctan(np.nanmax(np.hypot(gx, gz)))))


def plane_slope_deg(ter: "Terrain", x: float, z: float, radius_m: float, min_fraction: float = 0.5):
    """O2 (v0.7.6): 중심 (x, z)에서 수평거리 radius_m 안에 칸 중심이 있는 유효 지형 칸들의 (월드 x, z, 높이)에
    최소제곱 평면 h = a·x + b·z + c를 맞추고, 수평면 대비 경사 크기 atan(√(a²+b²))를 도로 낸다.
    반환 (경사 또는 nan, 정보). 실패 사유(정보 'failure'): 'outside'(중심이 격자 밖), 'too_few'(유효 칸 < 원 전체 칸의
    min_fraction 또는 < 3), 'non_finite'(높이 비유한만 남음), 'rank'(공선 등 랭크 부족). 실패를 0°로 두지 않는다.
    맵 경계에서 원이 잘리면 clipped=True (유효 칸이 충분하면 계산)."""
    info = {"method": "plane_fit", "radius_m": radius_m, "n_cells": 0, "n_full": 0, "clipped": False, "failure": None}
    i, j, inside = ter.idx(x, z)
    if not bool(inside):
        info["failure"] = "outside"
        return float("nan"), info
    c = ter.c
    k = int(math.ceil(radius_m / c)) + 1
    ii = np.arange(int(i) - k, int(i) + k + 1)
    jj = np.arange(int(j) - k, int(j) + k + 1)
    J, I = np.meshgrid(jj, ii)
    cx = ter.ox + (J + 0.5) * c
    cz = ter.oz + (I + 0.5) * c
    disc = np.hypot(cx - x, cz - z) <= radius_m
    info["n_full"] = int(disc.sum())
    inb = disc & (I >= 0) & (I < ter.nz) & (J >= 0) & (J < ter.nx)
    info["clipped"] = bool(inb.sum() < disc.sum())
    h = np.full(I.shape, np.nan)
    h[inb] = ter.h[I[inb], J[inb]]
    ok = inb & np.isfinite(h)
    n = int(ok.sum())
    info["n_cells"] = n
    if n < max(3, int(math.ceil(min_fraction * info["n_full"]))):
        info["failure"] = "non_finite" if inb.sum() >= max(3, min_fraction * info["n_full"]) else "too_few"
        return float("nan"), info
    A = np.c_[cx[ok] - x, cz[ok] - z, np.ones(n)]
    coef, _, rank, _ = np.linalg.lstsq(A, h[ok], rcond=None)
    if rank < 3:
        info["failure"] = "rank"
        return float("nan"), info
    a, b = map(float, coef[:2])
    info["uphill_az_deg"] = math.degrees(math.atan2(a, b)) % 360 if math.hypot(a,b)>1e-12 else None
    return math.degrees(math.atan(math.hypot(a,b))), info


def viewshed(ter: Terrain, sx: float, sz: float, eye_abs: float, target_h: float, max_range: float,
             step_m: float, xs: np.ndarray, zs: np.ndarray, sample_cell_m: float) -> np.ndarray:
    """(xs, zs) 칸 중심들이 사수 (sx, sz, eye_abs)에서 보이는지. 사거리 밖은 False."""
    return _viewshed(ter, sx, sz, eye_abs, target_h, max_range, step_m, xs, zs, sample_cell_m, False)


def viewshed_split(ter: Terrain, sx: float, sz: float, eye_abs: float, target_h: float, max_range: float,
                   step_m: float, xs: np.ndarray, zs: np.ndarray, sample_cell_m: float):
    """v0.7.7: (지형+장애물 격자 가시, 지형만 가시). 첫 값은 viewshed와 같다. 지형만 가시가 False면 지형 차폐."""
    return _viewshed(ter, sx, sz, eye_abs, target_h, max_range, step_m, xs, zs, sample_cell_m, True)


def _viewshed(ter, sx, sz, eye_abs, target_h, max_range, step_m, xs, zs, sample_cell_m, split):
    n_rays = max(360, int(math.ceil(2 * math.pi * max_range / sample_cell_m)))
    n_s = max(2, int(math.ceil(max_range / step_m)))
    ang = np.arange(n_rays) * (2 * math.pi / n_rays)              # 방위 (0 = +z, 시계 방향)
    r = (np.arange(n_s) + 1) * step_m
    px = sx + np.sin(ang)[:, None] * r[None, :]
    pz = sz + np.cos(ang)[:, None] * r[None, :]
    i, j, inside = ter.idx(px, pz)
    h = np.where(inside, getattr(ter,"surface",ter.h)[i, j], -np.inf)                    # 맵 밖은 막지 않음 (그 너머 칸도 맵 밖)
    blk = inside & ter.b[i, j]
    slope = (h - eye_abs) / r[None, :]
    slope = np.where(blk, np.inf, slope)
    horizon = np.maximum.accumulate(slope, axis=1)
    prev = np.concatenate([np.full((n_rays, 1), -np.inf), horizon[:, :-1]], axis=1)   # 그 표본 앞까지
    # 칸 → 광선·표본
    dx, dz = xs - sx, zs - sz
    d = np.hypot(dx, dz)
    a = np.mod(np.arctan2(dx, dz), 2 * math.pi)
    ri = np.mod(np.rint(a / (2 * math.pi / n_rays)).astype(int), n_rays)
    si = np.clip(np.rint(d / step_m).astype(int) - 1, 0, n_s - 1)
    ht = ter.height(xs, zs) + target_h
    with np.errstate(invalid="ignore", divide="ignore"):
        tslope = (ht - eye_abs) / np.maximum(d, 1e-6)
    vis = (tslope >= prev[ri, si]) & (d <= max_range) & np.isfinite(ht)
    near = d < step_m                                               # 사수 바로 옆 칸은 보인다
    out = vis | (near & np.isfinite(ht))
    if not split:
        return out
    slope_t = (h - eye_abs) / r[None, :]                            # 장애물을 뺀 지형만
    hor_t = np.maximum.accumulate(slope_t, axis=1)
    prev_t = np.concatenate([np.full((n_rays, 1), -np.inf), hor_t[:, :-1]], axis=1)
    vis_t = (tslope >= prev_t[ri, si]) & (d <= max_range) & np.isfinite(ht)
    return out, vis_t | (near & np.isfinite(ht))


def ballistic_angles(d: np.ndarray, dh: np.ndarray, v: float, g: float):
    """수평 거리 d, 높이 차 dh(표적 − 포구)를 맞히는 발사각(°) 낮은 쪽·높은 쪽. 해가 없으면 nan."""
    a = g * d * d / (2 * v * v)
    disc = d * d - 4 * a * (dh + a)
    ok = (disc >= 0) & (a > 0)
    s = np.sqrt(np.where(ok, disc, 0.0))
    with np.errstate(invalid="ignore", divide="ignore"):
        lo = np.degrees(np.arctan((d - s) / (2 * a)))
        hi = np.degrees(np.arctan((d + s) / (2 * a)))
    return np.where(ok, lo, np.nan), np.where(ok, hi, np.nan)
