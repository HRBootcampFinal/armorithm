"""E18 메시지 → 시점별 대표 표본 (설계 v0.4 4.2절).

E18 기존 필드 (C1.03 명세 v0.3): t_gen, episode_id, t_last, horizon_s, step_s, status, points[{dt, t, x, z, cov[xx,xz,zz], radius95}]
추가 요청 필드 (선택): points[].cells = {cell_m, origin_xz, ij: [[ix, iz], ...], n: [...], n_total, equal_weight, dilation}

반환 표본: list[(x, z, w)], Σw = 1. 평균 위치를 그 자체로 표본으로 쓰지 않는다 (갈래 예측 보존).
"""
from __future__ import annotations

import math
from typing import Callable, Optional

import numpy as np

GH = {1: ([0.0], [1.0]),
      3: ([-math.sqrt(3.0), 0.0, math.sqrt(3.0)], [1 / 6, 2 / 3, 1 / 6]),
      5: ([-2.856970013872806, -1.355626179974266, 0.0, 1.355626179974266, 2.856970013872806],
          [0.011257411327721, 0.222075922005613, 0.533333333333333, 0.222075922005613, 0.011257411327721])}


def _keep(x, z, cfg: dict, blocked: Optional[Callable]) -> bool:
    a, m = cfg["area"], cfg["area_margin_m"]
    if not (a[0] - m <= x <= a[1] + m and a[2] - m <= z <= a[3] + m):
        return False
    if not (0.0 <= x < 300.0 and 0.0 <= z < 300.0):
        return False
    return not (blocked is not None and blocked(x, z))


def _reduce(pts: list, b: float, max_reps: int) -> list:
    """묶음 크기 b 격자 안에서만 가중 무게중심으로 합치고, max_reps를 넘으면 가장 가벼운 묶음을 가장 가까운 묶음에 합친다."""
    groups = {}
    for x, z, w in pts:
        k = (int(math.floor(x / b)), int(math.floor(z / b)))
        g = groups.setdefault(k, [0.0, 0.0, 0.0])
        g[0] += x * w; g[1] += z * w; g[2] += w
    reps = [[g[0] / g[2], g[1] / g[2], g[2]] for g in groups.values() if g[2] > 0]
    while len(reps) > max_reps:
        reps.sort(key=lambda r: r[2])
        x0, z0, w0 = reps.pop(0)
        j = min(range(len(reps)), key=lambda i: (reps[i][0] - x0) ** 2 + (reps[i][1] - z0) ** 2)
        x1, z1, w1 = reps[j]
        reps[j] = [(x0 * w0 + x1 * w1) / (w0 + w1), (z0 * w0 + z1 * w1) / (w0 + w1), w0 + w1]
    return [tuple(r) for r in reps]


def samples_from_cells(pt: dict, cfg: dict, blocked=None) -> Optional[list]:
    c = pt.get("cells")
    if not c or not c.get("equal_weight", True):
        return None
    cm = float(c["cell_m"])
    ox, oz = c.get("origin_xz", [0.0, 0.0])
    tot = float(c.get("n_total") or sum(c["n"]))
    pts = []
    for (ix, iz), n in zip(c["ij"], c["n"]):
        x, z = ox + (ix + 0.5) * cm, oz + (iz + 0.5) * cm
        if n > 0 and _keep(x, z, cfg, blocked):
            pts.append((x, z, n / tot))
    if not pts:
        return []
    b = max(cm, float(pt.get("radius95") or 0.0) / cfg["bin_div"])
    reps = _reduce(pts, b, int(cfg["max_reps"]))
    s = sum(r[2] for r in reps)
    return [(x, z, w / s) for x, z, w in reps]


def samples_gaussian(pt: dict, cfg: dict, spacing_m: float, blocked=None) -> list:
    r95 = float(pt.get("radius95") or 0.0)
    cov = pt.get("cov")
    if cov is None or r95 <= spacing_m:
        n = 1
    else:
        n = 3 if r95 <= cfg["gauss_radius_large_m"] else 5
    mu = np.array([pt["x"], pt["z"]], float)
    if n == 1:
        pts = [(mu[0], mu[1], 1.0)]
    else:
        C = np.array([[cov[0], cov[1]], [cov[1], cov[2]]], float)
        val, vec = np.linalg.eigh(C)
        sd = np.sqrt(np.clip(val, 0.0, None))
        xs, ws = GH[n]
        pts = []
        for a, wa in zip(xs, ws):
            for b, wb in zip(xs, ws):
                p = mu + vec[:, 0] * sd[0] * a + vec[:, 1] * sd[1] * b
                pts.append((float(p[0]), float(p[1]), wa * wb))
    kept = [p for p in pts if _keep(p[0], p[1], cfg, blocked)]
    if not kept:
        return []
    s = sum(p[2] for p in kept)
    return [(x, z, w / s) for x, z, w in kept]


def point_samples(pt: dict, cfg: dict, spacing_m: float, blocked=None) -> tuple:
    """반환 (표본, 방식 'particle_cells' | 'gaussian_fallback')."""
    s = samples_from_cells(pt, cfg, blocked)
    if s is not None:
        return s, "particle_cells"
    return samples_gaussian(pt, cfg, spacing_m, blocked), "gaussian_fallback"


def cells_from_particles(pts: np.ndarray, cell_m: float = 2.0, dilation: float = 1.0) -> dict:
    """(N, 2) 파티클 → E18 추가 필드 cells (예측팀에 요청하는 형식의 참조 구현, 합성 시험용)."""
    pts = np.asarray(pts, float)
    if dilation != 1.0:
        c = pts.mean(0)
        pts = c + (pts - c) * dilation
    ij = np.floor(pts / cell_m).astype(int)
    u, n = np.unique(ij, axis=0, return_counts=True)
    return {"cell_m": cell_m, "origin_xz": [0.0, 0.0], "ij": u.tolist(), "n": n.tolist(),
            "n_total": int(len(pts)), "equal_weight": True, "dilation": dilation}
