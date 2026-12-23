"""v0.7.7 가시선 경계 처리: 적 → 칸 중심 선분과 /update_obstacle 상자(엔진이 실제 적용한 보정만큼 옮긴 것)를 연속 좌표로 대조한다.

평가용 가시선(src/evaluation)이나 정답을 쓰지 않는 엔진 쪽 독립 구현이다. 상자 높이 정보가 없어 상자는 완전 차폐(A-17, 격자와 같음).

부호 있는 여유 s (선분 S, 상자 B, 둘 다 볼록):
  S와 B의 내부가 겹치면  s = −(겹침을 없애는 데 필요한 최소 평행이동 거리)   (분리축 x, z, 선분 법선 n의 최소 겹침)
  겹치지 않으면         s = S와 B 사이 유클리드 거리 (≥ 0, 경계만 닿으면 0)
  여러 상자는 가장 작은 s (가장 강하게 막는 상자)를 쓴다.
  평행이동 기준이라 20 × 0.7 m 벽을 한가운데로 가로지르는 선분은 벽 끝까지의 거리만큼 s가 크게 음수 → 확실한 차폐.
분류 (margin δ = zones.obstacle_boundary.margin_m):
  s < −δ   내부 관통 (상자 경계가 δ 안에서 움직여도 막힘) → 장애물 차폐 확정
  s >  δ   바깥 통과 (δ 안에서 움직여도 안 막힘)          → 장애물로는 안 막힘 확정
  |s| ≤ δ  경계 (정확한 접촉 s = 0, 얕은 관통, 가까운 통과, 끝점이 상자 면에 붙은 경우 포함) → 어느 쪽인지 확정 못 함
시작점(적 위치)이나 끝점(칸 중심)이 상자 안이면 그 선분은 상자와 겹친다 (격자도 같은 경우 막힘).
δ는 시험값이다. 관찰 사례 값(0.2~0.6 m)을 오차 한계로 쓰지 않는다. 상자와 실제 충돌체의 차이·발사 원점 차이는 δ에 넣지 않았다(미확인).
"""
from __future__ import annotations

import numpy as np


def _pt_box_dist(px, pz, b):
    return np.hypot(np.maximum.reduce([b[0] - px, np.zeros_like(px), px - b[1]]),
                    np.maximum.reduce([b[2] - pz, np.zeros_like(pz), pz - b[3]]))


def _pt_seg_dist(px, pz, sx, sz, tx, tz):
    dx, dz = tx - sx, tz - sz
    L2 = dx * dx + dz * dz
    with np.errstate(invalid="ignore", divide="ignore"):
        u = np.where(L2 > 0, ((px - sx) * dx + (pz - sz) * dz) / np.where(L2 > 0, L2, 1.0), 0.0)
    u = np.clip(u, 0.0, 1.0)
    return np.hypot(px - (sx + u * dx), pz - (sz + u * dz))


def signed_clearance(sx: float, sz: float, tx: np.ndarray, tz: np.ndarray, box, skip_above=None) -> np.ndarray:
    """선분 (sx, sz)→(tx, tz) 각각과 상자 box = (x0, x1, z0, z1)의 부호 있는 여유 s (모듈 설명).
    skip_above를 주면, 분리축 간격(거리의 하한)이 그보다 큰 선분은 거리 계산 없이 inf (s > skip_above임은 같음)."""
    x0, x1, z0, z1 = (float(v) for v in box)
    tx = np.asarray(tx, float)
    tz = np.asarray(tz, float)
    # 분리축 x, z: 분리하는 데 필요한 이동 (양수 = 겹침)
    ox = np.minimum(np.maximum(sx, tx) - x0, x1 - np.minimum(sx, tx))
    oz = np.minimum(np.maximum(sz, tz) - z0, z1 - np.minimum(sz, tz))
    dx, dz = tx - sx, tz - sz
    L = np.hypot(dx, dz)
    safe = np.where(L > 0, L, 1.0)
    nx, nz = -dz / safe, dx / safe
    p = nx * sx + nz * sz                                         # 선분의 법선 투영 (한 점)
    cn = nx * (x0 + x1) / 2 + nz * (z0 + z1) / 2
    half = np.abs(nx) * (x1 - x0) / 2 + np.abs(nz) * (z1 - z0) / 2
    on = np.where(L > 0, half - np.abs(p - cn), np.inf)           # 길이 0 선분은 점: x·z 축만으로 충분
    depth = np.minimum(np.minimum(ox, oz), on)
    out = np.where(depth > 0, -depth, np.inf)
    need = depth <= 0
    if skip_above is not None:
        need &= -depth <= skip_above              # 분리축 간격 ≤ 거리. 간격이 skip_above보다 크면 거리도 크다
    if need.any():
        ux, uz = tx[need], tz[need]
        dist = np.minimum(_pt_box_dist(np.full_like(ux, sx), np.full_like(uz, sz), (x0, x1, z0, z1)),
                          _pt_box_dist(ux, uz, (x0, x1, z0, z1)))
        for cx, cz in ((x0, z0), (x0, z1), (x1, z0), (x1, z1)):
            dist = np.minimum(dist, _pt_seg_dist(cx, cz, sx, sz, ux, uz))
        out[need] = dist
    return out


def min_signed_clearance(sx: float, sz: float, tx: np.ndarray, tz: np.ndarray, boxes, reach_m: float,
                         margin_m: float = 0.0) -> np.ndarray:
    """모든 상자 중 가장 작은 s. 반환 배열에서 s > margin_m인 값은 정확한 값 대신 inf일 수 있다 (분류에는 같음).
    속도를 위한 거르기 (결과 분류는 바뀌지 않음):
      reach_m(가장 먼 끝점 거리 + 여유) 밖 상자는 건너뛴다.
      시작점이 상자에서 margin_m보다 멀면, margin_m만큼 넓힌 상자가 보이는 방위 범위(상자 꼭짓점 방위 범위 + asin(margin/최단거리))
      밖이거나 최단거리 − margin_m보다 가까운 끝점의 선분은 그 상자와 margin_m 안으로 오지 않으므로 계산하지 않는다."""
    tx = np.asarray(tx, float)
    tz = np.asarray(tz, float)
    out = np.full(tx.shape, np.inf)
    rx, rz = tx - sx, tz - sz
    dd = np.hypot(rx, rz)
    ang = np.arctan2(rx, rz)
    for b in boxes:
        dmin = float(_pt_box_dist(np.array([sx]), np.array([sz]), b)[0])
        if dmin > reach_m:
            continue
        if dmin <= margin_m + 1e-9:
            sel = np.ones(tx.shape, bool)
        else:
            ac = np.arctan2((b[0] + b[1]) / 2 - sx, (b[2] + b[3]) / 2 - sz)
            half = max(abs((np.arctan2(cx - sx, cz - sz) - ac + np.pi) % (2 * np.pi) - np.pi)
                       for cx in (b[0], b[1]) for cz in (b[2], b[3]))
            pad = np.arcsin(min(1.0, margin_m / dmin))
            sel = (np.abs((ang - ac + np.pi) % (2 * np.pi) - np.pi) <= half + pad + 1e-9) & (dd >= dmin - margin_m - 1e-9)
        if sel.any():
            out[sel] = np.minimum(out[sel], signed_clearance(sx, sz, tx[sel], tz[sel], b, margin_m))
    return out


def classify(s: np.ndarray, margin: float):
    """반환 (확실 차폐, 확실 통과, 경계) 마스크."""
    return s < -margin, s > margin, (s >= -margin) & (s <= margin)
