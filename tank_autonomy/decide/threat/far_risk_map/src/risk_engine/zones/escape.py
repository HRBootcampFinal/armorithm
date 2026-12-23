"""근거리 피신 안전지대 (C1.04). '어디가 안전한가'까지만 낸다. 갈 곳을 고르거나 이동 명령을 내지 않는다.

안전 칸: 위협 단계가 확정 L3 또는 NONE (= L1·L2 밖)이고 장애물 칸이 아님.
  J_HOLD·J_NOT_CONFIGURED 칸은 안전하다고 하지 않는다 (모름 ≠ 안전).
  평가 기준(config/evaluation.json near)과 같은 정의를 쓰되 코드는 공유하지 않는다.
도달 가능: 아군 현재 위치에서 직선 거리 D를 escape_time_limit_s 안에 갈 수 있음.
  t(D) = √(2D/a)                      (D ≤ v²/2a)
       = v/a + (D − v²/2a) / v        (그 밖)      v = vmax × w, a = accel × w (v6 실측)
  차체 회전 시간은 넣지 않았다 (차체 방향 선회율 미측정, versus에서는 차체 방향 NOT_AVAILABLE) → 도착 시간은 낙관적.
경로 확인 필요: 직선 위에 장애물 칸이 있거나 경사가 path_max_slope_deg를 넘음 (null이면 경사는 보지 않고 그렇게 적는다).
  경로 계획은 우리 담당이 아니다. 표시만 한다.
유지: safe_hold_s 동안 안전해야 한다. 위협 구역은 L2 horizon 동안의 선회만 반영하므로 horizon < safe_hold_s면 경고.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from ..quality import Q
from .los import Terrain
from .threat import CODE, J_HOLD, ThreatGrid

SAFE_CODES = (CODE["NONE"], CODE["L3"])


@dataclass
class EscapeResult:
    status: str                       # "OK" | J_HOLD
    t: Optional[float]
    own_xz: Optional[tuple]
    candidates: list = field(default_factory=list)   # 가까운 순 [{x, z, dist_m, eta_s, level, route_check_needed, route_reason}]
    safe_mask: Optional[np.ndarray] = None            # 안전 칸 (도달 여부 무관)
    reachable_safe_mask: Optional[np.ndarray] = None  # 안전 + 시간 안 도달
    reasons: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    counts: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {"status": self.status, "t": self.t, "own_xz": self.own_xz, "candidates": self.candidates,
                "reasons": self.reasons, "warnings": self.warnings, "counts": self.counts}


def eta_s(dist, vmax, accel):
    dist = np.asarray(dist, float)
    d_acc = vmax * vmax / (2 * accel)
    return np.where(dist <= d_acc, np.sqrt(2 * dist / accel), vmax / accel + (dist - d_acc) / vmax)


def _route_check(ter_h, blocked, grid: ThreatGrid, x0, z0, x1, z1, step, max_slope):
    n = max(2, int(math.ceil(math.hypot(x1 - x0, z1 - z0) / step)) + 1)
    xs = np.linspace(x0, x1, n)
    zs = np.linspace(z0, z1, n)
    i = np.clip(np.floor((zs - grid.origin[1]) / grid.cell_m).astype(int), 0, grid.nz - 1)
    j = np.clip(np.floor((xs - grid.origin[0]) / grid.cell_m).astype(int), 0, grid.nx - 1)
    why = []
    if blocked[i, j][1:].any():
        why.append("직선 위 장애물")
    if max_slope is not None and ter_h is not None:
        h = ter_h[i, j]
        seg = math.hypot(x1 - x0, z1 - z0) / (n - 1)
        if seg > 0 and np.degrees(np.arctan(np.abs(np.diff(h)) / seg)).max() > max_slope:
            why.append(f"경사 > {max_slope}°")
    return why


def compute_escape(frame, grid: ThreatGrid, cfg: dict, heights_on_grid: Optional[np.ndarray] = None) -> EscapeResult:
    ec = cfg["zones"]["escape"]
    q = frame.quality
    res = EscapeResult(status="OK", t=frame.t, own_xz=None)
    if q.mode == "versus":
        res.warnings.append("versus 모드 안전지대: 실제 versus 로그로 미검증 (A-15)")
    if q.own_pose != Q.OK or frame.own is None or frame.own.x is None or frame.own.z is None:
        res.status = J_HOLD
        bad = {k: v.value for k, v in q.own_fields.items() if k in ("position", "turret_az", "gun_pitch") and v != Q.OK}
        txt = ", ".join(f"아군 {k} {v}" + (f" ({q.own_reasons[k]})" if q.own_reasons.get(k) else "") for k, v in bad.items())
        res.reasons.append(f"아군 자세 품질 {q.own_pose.value}" + (f": {txt}" if txt else "") + " → 안전지대 보류")
        if q.own_unchanged_s is not None:
            res.reasons.append(f"{q.mode}: own_unchanged_s = {q.own_unchanged_s:.1f} s")
        return res
    if q.own_unchanged_s is not None and q.own_unchanged_s > 0:
        res.warnings.append(f"{q.mode}: 아군 위치 값이 {q.own_unchanged_s:.1f} s째 그대로 (멈춤 판정 창 안)")
    hold = cfg["zones"]["l2_horizon_s"]
    if hold is None or hold < ec["safe_hold_s"]:
        res.warnings.append(f"L2 horizon {hold} s < safe_hold_s {ec['safe_hold_s']} s: 유지 시간 동안 적이 더 돌릴 수 있음")
    ox, oz = frame.own.x, frame.own.z
    res.own_xz = (ox, oz)
    w = ec["max_weight"]
    vmax, acc = ec["vmax_m_s_per_weight"] * w, ec["accel_m_s2_per_weight"] * w
    X, Z = grid.centers()
    dist = np.hypot(X - ox, Z - oz)
    eta = eta_s(dist, vmax, acc)
    safe = np.isin(grid.level, SAFE_CODES) & ~grid.occupied
    reach = eta <= ec["escape_time_limit_s"]
    res.safe_mask = safe
    res.reachable_safe_mask = safe & reach
    res.counts = {"safe_cells": int(safe.sum()), "reachable_safe_cells": int((safe & reach).sum()),
                  "undecided_cells": int(np.isin(grid.level, (CODE[J_HOLD], CODE["J_NOT_CONFIGURED"])).sum())}
    here = grid.level_at(ox, oz)
    res.counts["own_cell_level"] = here.get("level")
    if not res.reachable_safe_mask.any():
        res.reasons.append(f"{ec['escape_time_limit_s']} s 안에 갈 수 있는 안전 칸 없음")
        if res.counts["undecided_cells"]:
            res.reasons.append(f"미정 칸 {res.counts['undecided_cells']}개 (J_HOLD·J_NOT_CONFIGURED)는 안전으로 보지 않음")
        return res
    if heights_on_grid is None and frame.terrain is not None:
        g = frame.terrain
        heights_on_grid = Terrain(g.heights, g.blocked, g.origin_x, g.origin_z, g.cell_m).height(X, Z)
    ii, jj = np.nonzero(res.reachable_safe_mask)
    order = np.argsort(dist[ii, jj], kind="stable")[: ec["max_candidates"]]
    for k in order:
        i, j = int(ii[k]), int(jj[k])
        x, z = float(X[i, j]), float(Z[i, j])
        rw = _route_check(heights_on_grid, grid.occupied, grid, ox, oz, x, z, ec["route_step_m"], ec["path_max_slope_deg"])
        res.candidates.append({"x": round(x, 2), "z": round(z, 2), "dist_m": round(float(dist[i, j]), 2),
                               "eta_s": round(float(eta[i, j]), 2), "level": CODE_NAME_SAFE[int(grid.level[i, j])],
                               "route_check_needed": bool(rw), "route_reason": rw})
    if ec["path_max_slope_deg"] is None:
        res.warnings.append("path_max_slope_deg null: 직선 경로의 경사는 확인하지 않음 (장애물만 확인)")
    return res


CODE_NAME_SAFE = {CODE["NONE"]: "NONE", CODE["L3"]: "L3"}
