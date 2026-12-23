"""적 위치 앵커별 위협구역 엔진 결과 캐시와 포구 각도 판정.

앵커 결과 (적 위치에만 의존, 엔진 compute_threat를 그대로 1회 호출해 layers에서 꺼낸다 — 가시선·장애물·사거리는 다시 계산하지 않음)
  sure    확실히 보임 (v0.7.7 경계 판정에서 확실 통과)          = layers.visible & ~visible_boundary_uncertain
  amb     경계 미정 (보임/안 보임 두 가정)                      = layers.visible_boundary_uncertain
  hit     탄도상 맞힐 수 있음                                   = layers.hittable   (None → hit_ok False)
  circle  사거리 원 안                                          = layers.range_circle (None → circle_ok False)

포구 각도 판정 (가정 A14): 엔진 _grade의 각도 단계를 캐시 위에서 재현한다.
  L3 = 노출 ∧ 원 / L2 = 후보 ∧ Δθ ≤ 선회율·weight·h / L1 = 후보 ∧ Δθ ≤ k·σθ + base, 후보 = 노출 ∧ hit ∧ 원
  모래시계 판정은 엔진 함수 threat._bidirectional을 그대로 호출한다 (v0.7.7 기존 판정, 실제 아군 위치 사용).
  경계 칸: 보임 가정(sure ∪ amb)과 안 보임 가정(sure)의 등급 → 하한 = 작은 쪽, 상한 = 큰 쪽 (엔진 _enemy와 같음).
  엔진 직접 호출과의 칸 단위 동일성은 tests/test_risk_map_mvp.py가 확인한다.
"""
from __future__ import annotations

import math
import os
from collections import OrderedDict
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .config import resolve
from .context import EngineContext

from risk_engine.zones.threat import L1, L2, L3, NONE, _bidirectional, angdiff, compute_threat  # noqa: E402


@dataclass
class AnchorData:
    x: float
    z: float
    status: str                 # "OK" | "HOLD_ALL"
    hit_ok: bool
    circle_ok: bool
    ground: float
    eye_abs: float
    radius_m: Optional[float]
    idx: np.ndarray             # 평면 칸 번호 (등급 ≥ L3가 될 수 있는 칸: 노출 가능 ∧ 원 안)
    sure: np.ndarray            # idx 위 bool
    hit: np.ndarray             # idx 위 bool
    d: np.ndarray               # idx 위 수평거리 (m, float32)
    brg: np.ndarray             # idx 위 방위 (°, 0 = +z 시계방향)
    dh: np.ndarray              # idx 위 칸 지면 − 적 포구 높이 (m)


class AnchorCache:
    def __init__(self, ctx: EngineContext, rm_cfg: dict):
        a = rm_cfg["anchors"]
        self.ctx = ctx
        self.sp = float(a["spacing_m"])
        self.x0, self.z0 = float(a["x_min"]), float(a["z_min"])
        self.nax = int(math.floor((a["x_max"] - self.x0) / self.sp)) + 1
        self.naz = int(math.floor((a["z_max"] - self.z0) / self.sp)) + 1
        self.dir = os.path.join(resolve(a["cache_dir"]), ctx.key() + f"_sp{self.sp:g}")
        os.makedirs(self.dir, exist_ok=True)
        self.lru: OrderedDict = OrderedDict()
        self.lru_size = int(a.get("lru_size", 400))
        self.builds = 0
        self.hits = 0
        n = ctx.nx * ctx.nz
        xs = (np.arange(ctx.nx) + 0.5) * ctx.cell_m
        zs = (np.arange(ctx.nz) + 0.5) * ctx.cell_m
        X, Z = np.meshgrid(xs, zs)
        self.Xf, self.Zf = X.ravel(), Z.ravel()
        self.Hf = ctx.heights.ravel()
        self.n = n
        zc = ctx.cfg["zones"]
        self.eye_h = float(zc["eye_height_m"])

    # ---------------------------------------------------------------- 앵커 좌표
    def anchor_pos(self, ia: int, ja: int) -> tuple:
        return self.x0 + ia * self.sp, self.z0 + ja * self.sp

    def in_map(self, x: float, z: float) -> bool:
        return 0.0 <= x < self.ctx.nx * self.ctx.cell_m and 0.0 <= z < self.ctx.nz * self.ctx.cell_m

    def _occ(self, x: float, z: float) -> bool:
        j, i = int(x // self.ctx.cell_m), int(z // self.ctx.cell_m)
        return bool(self.ctx.occupied[i, j])

    def snap(self, x: float, z: float) -> Optional[tuple]:
        """가장 가까운 맵 안·장애물 밖 앵커 (ia, ja). 앵커 범위 밖이면 None."""
        ia0 = int(round((x - self.x0) / self.sp))
        ja0 = int(round((z - self.z0) / self.sp))
        best = None
        for r in (0, 1, 2):
            for ia in range(ia0 - r, ia0 + r + 1):
                for ja in range(ja0 - r, ja0 + r + 1):
                    if max(abs(ia - ia0), abs(ja - ja0)) != r or not (0 <= ia < self.nax and 0 <= ja < self.naz):
                        continue
                    ax, az = self.anchor_pos(ia, ja)
                    if not self.in_map(ax, az) or self._occ(ax, az):
                        continue
                    dd = (ax - x) ** 2 + (az - z) ** 2
                    if best is None or dd < best[0]:
                        best = (dd, ia, ja)
            if best is not None:
                return best[1], best[2]
        return None

    def all_anchors(self) -> list:
        out = []
        for ia in range(self.nax):
            for ja in range(self.naz):
                ax, az = self.anchor_pos(ia, ja)
                if self.in_map(ax, az) and not self._occ(ax, az):
                    out.append((ia, ja))
        return out

    def path(self, ia: int, ja: int) -> str:
        return os.path.join(self.dir, f"a_{ia:03d}_{ja:03d}.npz")

    # ---------------------------------------------------------------- 생성 (엔진 1회 호출)
    def build_raw(self, ia: int, ja: int) -> dict:
        ax, az = self.anchor_pos(ia, ja)
        ctx = self.ctx
        g = compute_threat(ctx.frame([ctx.track(ax, az, 0.0, 1.0)]), ctx.cfg)
        lay = g.layers.get("E")
        shape = (ctx.nz, ctx.nx)
        z = np.zeros(shape, bool)
        if lay is None or lay.get("visible") is None:
            return dict(x=ax, z=az, status="HOLD_ALL", hit_ok=False, circle_ok=False, radius=np.nan,
                        sure=np.packbits(z), amb=np.packbits(z), hit=np.packbits(z), circle=np.packbits(z))
        vis = np.asarray(lay["visible"], bool)
        amb = np.asarray(lay.get("visible_boundary_uncertain", z), bool)
        hit = lay.get("hittable")
        circ = lay.get("range_circle")
        rc = (g.flags.get("range_circle") or {}).get("E") or {}
        return dict(x=ax, z=az, status="OK", hit_ok=hit is not None, circle_ok=circ is not None,
                    radius=np.nan if rc.get("radius_m") is None else float(rc["radius_m"]),
                    sure=np.packbits(vis & ~amb), amb=np.packbits(amb),
                    hit=np.packbits(np.asarray(hit, bool) if hit is not None else z),
                    circle=np.packbits(np.asarray(circ, bool) if circ is not None else z))

    def ensure(self, ia: int, ja: int) -> None:
        p = self.path(ia, ja)
        if not os.path.exists(p):
            raw = self.build_raw(ia, ja)
            tmp = p + ".tmp.npz"
            np.savez_compressed(tmp, **{k: np.asarray(v) for k, v in raw.items()})
            os.replace(tmp, p)
            self.builds += 1

    # ---------------------------------------------------------------- 읽기
    def get(self, ia: int, ja: int) -> AnchorData:
        k = (ia, ja)
        if k in self.lru:
            self.lru.move_to_end(k)
            self.hits += 1
            return self.lru[k]
        self.ensure(ia, ja)
        with np.load(self.path(ia, ja)) as archive:
            f = dict(archive)
        n = self.n
        unpack = lambda a: np.unpackbits(f[a])[:n].astype(bool)  # noqa: E731
        ax, az = float(f["x"]), float(f["z"])
        status = str(f["status"])
        ground = float(self.ctx.heights[int(az // self.ctx.cell_m), int(ax // self.ctx.cell_m)])
        if status == "HOLD_ALL":
            idx = np.arange(n)
            sure = np.zeros(n, bool)
            hit = np.ones(n, bool)
        else:
            sure_f, amb_f = unpack("sure"), unpack("amb")
            circle_f = unpack("circle") if bool(f["circle_ok"]) else np.ones(n, bool)
            hit_f = unpack("hit") if bool(f["hit_ok"]) else np.ones(n, bool)
            idx = np.flatnonzero((sure_f | amb_f) & circle_f)
            sure, hit = sure_f[idx], hit_f[idx]
        dx, dz = self.Xf[idx] - ax, self.Zf[idx] - az
        eye = ground + self.eye_h
        ad = AnchorData(ax, az, status, bool(f["hit_ok"]), bool(f["circle_ok"]), ground, eye,
                        None if np.isnan(float(f["radius"])) else float(f["radius"]), idx.astype(np.int32), sure, hit,
                        np.hypot(dx, dz).astype(np.float32),
                        np.mod(np.degrees(np.arctan2(dx, dz)), 360.0).astype(np.float32),
                        (self.Hf[idx] - eye).astype(np.float32))
        self.lru[k] = ad
        if len(self.lru) > self.lru_size:
            self.lru.popitem(last=False)
        return ad

    # ---------------------------------------------------------------- 포구 각도 판정
    def levels(self, ad: AnchorData, muzzle_az: Optional[float], sigma: Optional[float], own_x=None, own_z=None, *, assumed=False):
        """앵커 ad의 후보 칸(ad.idx) 위 (하한, 상한, 선회시간 s, 모래시계 여부). 엔진 _grade·_enemy 각도 단계와 같은 규칙."""
        zc = self.ctx.cfg["zones"]
        tu = self.ctx.turret
        m = ad.idx.size
        if ad.status == "HOLD_ALL":
            return np.zeros(m, np.int8), np.full(m, L1, np.int8), np.zeros(m, np.float32), False
        rate = tu.yaw_rate_deg_s_per_weight * zc["l2_max_weight"]
        horizon = zc["l2_horizon_s"]
        reach = None if horizon is None else rate * horizon
        base, k = zc["base_dispersion_deg"], zc["l1_k_sigma"]
        alpha = None if (base is None or k is None or sigma is None) else k * sigma + base
        exp_hi = np.ones(m, bool)
        exp_lo = ad.sure
        hit = ad.hit
        bidir = False
        if muzzle_az is None:
            dth = None
            tt = np.zeros(m, np.float32)
        else:
            dth = angdiff(ad.brg, muzzle_az)
            tr = self.ctx.track(ad.x, ad.z, muzzle_az, sigma)
            bidir = not assumed and bool(_bidirectional(tr, self.ctx.own(own_x, own_z), zc, "적 E", [], {}))
            if bidir:
                dth = np.minimum(dth, angdiff(ad.brg, (muzzle_az + 180.0) % 360.0))
            tt = (dth / rate).astype(np.float32)

        def grade(exposed):
            lo = np.where(exposed, L3, NONE).astype(np.int8)
            hi = lo.copy()
            cand = exposed & hit
            if dth is None:
                hi[cand] = L1
                return lo, hi
            in_l1 = None if alpha is None else cand & (dth <= alpha)
            in_reach = None if reach is None else cand & (dth <= reach)
            if in_l1 is not None and in_reach is not None:
                lo[in_reach] = L2; hi[in_reach] = L2
                lo[in_l1] = L1; hi[in_l1] = L1
            elif in_l1 is not None:
                hi[cand & ~in_l1] = L2
                lo[in_l1] = L1; hi[in_l1] = L1
            elif in_reach is not None:
                lo[in_reach] = L2
                hi[cand] = L1
            else:
                hi[cand] = L1
            return lo, hi

        lo_a, hi_a = grade(exp_hi)
        lo_b, hi_b = grade(exp_lo)
        lo, hi = np.minimum(lo_a, lo_b), np.maximum(hi_a, hi_b)
        if not ad.hit_ok:                       # R-01: 탄도 가능 여부 미정이면 하한을 NONE으로 (사거리 원 사용 설정)
            lo[:] = NONE
        return lo, hi, tt, bidir
