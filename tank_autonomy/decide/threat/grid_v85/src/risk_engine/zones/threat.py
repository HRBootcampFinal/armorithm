"""Tank Challenge simulation v8.5. Map-wide reach, no fixed distance cutoffs."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from ..config import require_zones
from ..quality import Q
from . import boundary as _bnd
from .trajectory import collisions, GROUND, OBJECT
from .los import Terrain, ballistic_angles, plane_slope_deg, shift_blocked_x, viewshed, viewshed_split
from .map_id import resolve_offset

NONE, L3, L2, L1 = 0, 1, 2, 3
NAMES = {NONE: "NONE", L3: "L3", L2: "L2", L1: "L1"}
J_HOLD, J_NOT_CONFIGURED = "J_HOLD", "J_NOT_CONFIGURED"
ALL_STATES = ("L1", "L2", "L3", "NONE", J_HOLD, J_NOT_CONFIGURED)
CODE = {"NONE": 0, "L3": 1, "L2": 2, "L1": 3, J_HOLD: 4, J_NOT_CONFIGURED: 5}
CODE_NAME = {v: k for k, v in CODE.items()}
HOLD_TRACK_Q = {Q.LOST, Q.STALE, Q.INVALID, Q.FROZEN, Q.LOW_CONF, Q.MISSING, Q.NOT_AVAILABLE,
                Q.OUT_OF_ORDER, Q.DUPLICATE, Q.CROSS_EPISODE, Q.NOT_RECEIVED, Q.INIT_PENDING}
WHY_HOLD, WHY_NC = 1, 2
WHY_BND = 4      # v0.7.7: 장애물 경계 근사로 가시 여부를 확정 못 해 등급이 갈림 (J_HOLD로 표시)


@dataclass
class ThreatGrid:
    episode: int
    t: Optional[float]
    param_version: str
    mode: Optional[str]
    cell_m: float
    origin: tuple
    nx: int
    nz: int
    level: np.ndarray            # 칸 코드 (CODE)
    lower: np.ndarray            # 단계 하한 0~3
    upper: np.ndarray            # 단계 상한 0~3
    cause: np.ndarray            # 원인 적 인덱스 (enemy_ids), -1 = 없음
    occupied: np.ndarray         # 장애물 칸 (보정 후). 아군이 설 수 없음 (단계는 그대로 계산)
    enemy_ids: list
    reasons: list = field(default_factory=list)
    input_quality: dict = field(default_factory=dict)
    flags: dict = field(default_factory=dict)
    layers: dict = field(default_factory=dict)   # v0.7.5: 적 id → 분리 마스크 (설정 l3_range_mode가 있을 때만)

    def ij(self, x, z):
        j = int(math.floor((x - self.origin[0]) / self.cell_m))
        i = int(math.floor((z - self.origin[1]) / self.cell_m))
        return (i, j) if 0 <= i < self.nz and 0 <= j < self.nx else None

    def centers(self):
        xs = self.origin[0] + (np.arange(self.nx) + 0.5) * self.cell_m
        zs = self.origin[1] + (np.arange(self.nz) + 0.5) * self.cell_m
        return np.meshgrid(xs, zs)

    def level_at(self, x: float, z: float) -> dict:
        ij = self.ij(x, z)
        if ij is None:
            return {"level": None, "reason": "격자 밖"}
        c = int(self.cause[ij])
        return {"level": CODE_NAME[int(self.level[ij])], "lower": NAMES[int(self.lower[ij])],
                "upper": NAMES[int(self.upper[ij])], "cause": self.enemy_ids[c] if c >= 0 else None,
                "occupied": bool(self.occupied[ij])}

    def summarize_points(self, points) -> list:
        return [dict(self.level_at(x, z), x=float(x), z=float(z)) for x, z in points]

    def counts(self) -> dict:
        out = {s: 0 for s in ALL_STATES}
        u, n = np.unique(self.level, return_counts=True)
        out.update({CODE_NAME[int(k)]: int(v) for k, v in zip(u, n)})
        return out

    def to_dict(self, with_cells: bool = False) -> dict:
        d = {"episode": self.episode, "t": self.t, "param_version": self.param_version, "mode": self.mode,
             "cell_m": self.cell_m, "origin": list(self.origin), "nx": self.nx, "nz": self.nz,
             "enemy_ids": self.enemy_ids, "reasons": self.reasons, "input_quality": self.input_quality,
             "flags": self.flags, "counts": self.counts()}
        if with_cells:
            for k in ("level", "lower", "upper", "cause", "occupied"):
                d[k] = getattr(self, k).astype(int).tolist()
        return d


def angdiff(a, b):
    return np.abs(np.mod(np.asarray(a, float) - b + 180.0, 360.0) - 180.0)


def _shape(cfg, frame):
    c = cfg["zones"]["cell_m"]
    if frame.terrain is not None:
        g = frame.terrain
        return g.origin_x, g.origin_z, int(round(g.nx * g.cell_m / c)), int(round(g.nz * g.cell_m / c))
    b = cfg["bounds"]
    return b["x_min"], b["z_min"], int(round((b["x_max"] - b["x_min"]) / c)), int(round((b["z_max"] - b["z_min"]) / c))


def obstacle_offset(frame, cfg, offset_x_m=None) -> tuple:
    """쓸 보정값과 근거. 반환 (offset_m, map_id, 근거). offset_x_m을 주면 그 값(보정 전후 비교용 덮어쓰기).
    D-2 (v0.5.0): 설정에 zones.obstacle_offset_by_map이 있으면 받은 상자로 맵을 식별해 맵별 값을 쓴다."""
    if offset_x_m is not None:
        return offset_x_m, None, f"호출자 덮어쓰기 {offset_x_m} m"
    if frame.terrain is None or frame.terrain.source != "local":
        return cfg["zones"]["obstacle_offset_x_m"], None, "local 격자 아님 (보정 적용 안 함)"
    return resolve_offset(frame.terrain, cfg["zones"])


def terrain_for_zones(frame, cfg, offset_x_m=None):
    """보정한 장애물 칸을 쓴 지형. /update_obstacle 상자로 만든 격자(source local)에만 보정을 적용한다."""
    g = frame.terrain
    blocked = np.asarray(g.blocked, bool)
    off = obstacle_offset(frame, cfg, offset_x_m)[0]
    cells = 0
    if g.source == "local" and off:
        cells = int(math.floor(off / g.cell_m + 0.5))
        blocked = shift_blocked_x(blocked, cells)
    ter = Terrain(g.heights, blocked, g.origin_x, g.origin_z, g.cell_m)
    if isinstance(g.fill_info,dict) and "surface" in g.fill_info:
        ter.surface = g.fill_info["surface"]
    return ter, cells


TILT_METHODS = ("local_max", "plane_fit", "plane_fit_capped", "zero")


def _tilt_slope(ter, x, z, zc):
    """차체 평면을 추정해 경사와 오르막 방위를 반환한다.
    설정 zones.tilt_slope_method (v0.7.6):
      local_max        O1. Terrain.max_slope_deg (v0.7.5 이하 동작. 키가 없을 때도 이것)
      plane_fit        O2. los.plane_slope_deg, 반경 tilt_plane_radius_m (사용자 잠정 채택 2026-12-18)
      plane_fit_capped O3 비교군. O2에 tilt_slope_cap_deg 상한 (비교용, 기본 설정에는 쓰지 않음)
      zero             O4 비교군. 0°
    실패(nan)는 0°로 두지 않는다 → 호출부가 고저각 한계 미정(J_HOLD)으로 처리 (v0.7.6 설정에서만)."""
    m = zc.get("tilt_slope_method", "local_max")
    if m == "local_max":
        s = ter.max_slope_deg(x, z, zc["tilt_slope_radius_m"])
        return s, {"method": m, "window": "square (2r+3) cells, r = round(tilt_slope_radius_m / cell)", "failure": None if np.isfinite(s) else "outside"}
    if m == "zero":
        return 0.0, {"method": m, "failure": None}
    if m in ("plane_fit", "plane_fit_capped"):
        s, info = plane_slope_deg(ter, x, z, zc["tilt_plane_radius_m"])
        if m == "plane_fit_capped" and np.isfinite(s):
            info["uncapped_deg"] = round(s, 3)
            s = min(s, zc["tilt_slope_cap_deg"])
        info["method"] = m
        return s, info
    raise ValueError(f"tilt_slope_method 모름: {m}")


def _lost_policy(tr, zc, own):
    """v0.7.8 예외 1 (설정 zones.lost_track_policy): 보이다가 사라진 적 = 예측 위치가 있는 트랙.
    반환 None(적용 안 함) 또는 {"aim_az": 정조준 방위 또는 None, "conservative": bool, "quality": 품질}.
    위치가 없으면 예측 위치로 볼 것이 없으므로 적용하지 않는다 (예전대로 구역 전체 J_HOLD)."""
    p = zc.get("lost_track_policy")
    if not isinstance(p, dict):
        return None
    if tr.quality.value not in tuple(p.get("applies_to", ())):
        return None
    if tr.x is None or tr.z is None:
        return None
    az = None
    if p.get("assume_aimed_at_own") and own is not None and own.x is not None and own.z is not None:
        az = math.degrees(math.atan2(own.x - tr.x, own.z - tr.z)) % 360.0
    return {"aim_az": az, "conservative": bool(p.get("conservative_when_unknown")), "quality": tr.quality.value}


def _current_pitch_reach(tr, ter, eye, zc):
    """v0.7.5: 지금 포구 방위·월드 고저각으로 쏜 탄의 지면 도달 수평거리. (거리 또는 None, 사유)."""
    if tr.gun_pitch_deg is None:
        return None, "고저각 없음 (트랙에 gun_pitch_deg 없음)"
    if tr.gun_pitch_frame != "world":
        return None, f"고저각 기준 {tr.gun_pitch_frame or '미상'} → 월드 고저각으로 바꿀 근거 없음"
    if tr.muzzle_az_deg is None:
        return None, "포구 방위 없음"
    v0, g = zc["muzzle_speed_m_s"], zc["gravity_m_s2"]
    if v0 is None or g is None:
        return None, "탄도 설정 null"
    th = math.radians(tr.gun_pitch_deg)
    az = math.radians(tr.muzzle_az_deg)
    step = zc["los_step_m"]
    c2 = 2 * v0 * v0 * math.cos(th) ** 2
    d = step
    while d <= math.hypot(ter.nx,ter.nz)*ter.c:
        x, z = tr.x + d * math.sin(az), tr.z + d * math.cos(az)
        gh = float(ter.height(x, z))
        if not np.isfinite(gh):
            return None, f"맵 경계에서 잘림 (도달거리 {d - step:.1f} m 이상)"
        if eye + d * math.tan(th) - g * d * d / c2 <= gh:
            return round(d, 1), "계산 (추정 탄도 모델)"
        d += step
    return None, "맵 안에서 지면 도달 없음"


def _enemy(tr, ter, X, Z, cfg, turret, reasons, flags, own=None, layers=None, bctx=None):
    """적 1대 → (하한, 상한, 미정 원인 비트) 배열.
    bctx (v0.7.7)가 있으면 장애물 차폐를 상자와 연속 좌표로 대조하고, 경계 칸은 보임·안 보임 두 가정의 등급을 하한·상한에 넣는다."""
    zc = cfg["zones"]
    shape = X.shape
    tag = f"적 {tr.track_id}"
    lo = np.zeros(shape, np.int8)
    hi = np.zeros(shape, np.int8)
    why = np.zeros(shape, np.int8)
    pol = _lost_policy(tr, zc, own)                   # v0.7.8 예외 1 (없으면 None)
    if (tr.quality in HOLD_TRACK_Q and pol is None) or tr.x is None or tr.z is None:
        hi[:] = L1
        why[:] = WHY_HOLD
        reasons.append(f"{tag}: 트랙 {tr.quality.value}{' (위치 없음)' if tr.x is None else ''} → 그 적의 구역 전체 J_HOLD")
        return lo, hi, why
    if pol is not None:
        fl = flags.setdefault("lost_track_policy", {})
        fl[tr.track_id] = {"quality": pol["quality"], "assumed_muzzle_az_deg": None if pol["aim_az"] is None else round(pol["aim_az"], 2),
                           "conservative_when_unknown": pol["conservative"],
                           "basis": "사용자 개념 정의 예외 1: 예측 위치 + 정조준 가정 (인식값 아님)"}
        reasons.append(f"{tag}: 트랙 {tr.quality.value} → 사라진 적 예외 적용 "
                       f"({'포구 방위를 적→아군 ' + format(pol['aim_az'], '.1f') + '°로 가정' if pol['aim_az'] is not None else '아군 위치 없어 정조준 가정 못 함'}"
                       f"{', 미특정 요소는 보수적으로' if pol['conservative'] else ''})")
    ground = float(ter.height(tr.x, tr.z))
    if not np.isfinite(ground):
        hi[:] = L1
        why[:] = WHY_HOLD
        reasons.append(f"{tag}: 위치 ({tr.x:.1f}, {tr.z:.1f})가 지형 격자 밖 → J_HOLD")
        return lo, hi, why
    eye = ground + zc["eye_height_m"]
    d = np.hypot(X - tr.x, Z - tr.z)
    # Resolve reach on the entire terrain before casting visibility rays.
    reach_data = reach_map(ter,tr.x,tr.z,X,Z,zc,turret,with_arc=True)
    # Preserve v8.0 LOS sample bearings. The envelope only sizes the ray grid.
    radius = reach_data[3].get("los_envelope_m", reach_data[0])
    rng = max(zc["los_step_m"],float(d.max()) if radius is None else radius)
    flags.setdefault("_reach",{})[tr.track_id] = reach_data
    if flags.get("_point"):
        exposed = np.array([[direct_los(ter,tr.x,tr.z,eye,own.x,own.z,zc["target_height_m"])]])
        return _grade(tr,ter,X,Z,d,eye,exposed,cfg,turret,reasons,flags,own,layers,lo,hi,why)
    if bctx is None:
        vis = viewshed(ter, tr.x, tr.z, eye, zc["target_height_m"], rng, zc["los_step_m"],
                       X.ravel(), Z.ravel(), zc["cell_m"]).reshape(shape)
        return _grade(tr, ter, X, Z, d, eye, vis & (d <= rng), cfg, turret, reasons, flags, own, layers, lo, hi, why)
    # v0.7.7 가시선 경계 처리 (zones.obstacle_boundary): 지형 차폐는 격자, 장애물 차폐는 상자와 연속 좌표로 대조
    vis, vis_t = (a.reshape(shape) for a in viewshed_split(ter, tr.x, tr.z, eye, zc["target_height_m"], rng, zc["los_step_m"],
                                                           X.ravel(), Z.ravel(), zc["cell_m"]))
    m = bctx["margin_m"]
    cand = vis_t & (d <= rng)                                   # 지형만으로는 보이는 사거리 안 칸 (지형 차폐 칸은 판단 안 함)
    s = np.full(shape, np.inf)
    if cand.any() and len(bctx["boxes"]):
        s[cand] = _bnd.min_signed_clearance(tr.x, tr.z, X[cand], Z[cand], bctx["boxes"], float(d[cand].max()) + m, m)
    sure_blk, sure_clr, amb = _bnd.classify(s, m)
    sure_blk &= cand
    sure_clr &= cand
    amb &= cand
    exp_lo = sure_clr                                           # 확실히 보임
    exp_hi = sure_clr | amb                                     # 보일 수 있음
    lo_a, hi_a, why_a = _grade(tr, ter, X, Z, d, eye, exp_hi, cfg, turret, reasons, flags, own, layers,
                               lo.copy(), hi.copy(), why.copy())
    held = np.zeros(shape, bool)
    if amb.any() and pol is not None and pol["conservative"]:
        reasons.append(f"{tag}: 장애물 경계 {int(amb.sum())}칸 → 사라진 적 예외로 '보임' 가정 (J_HOLD 안 함, 보수적)")
        flags.setdefault("lost_track_policy", {}).setdefault(tr.track_id, {})["boundary_cells_assumed_visible"] = int(amb.sum())
    elif amb.any():
        lo_b, hi_b, why_b = _grade(tr, ter, X, Z, d, eye, exp_lo, cfg, turret, [], {"predicted": [], "_reach": flags["_reach"]}, own, None,
                                   lo.copy(), hi.copy(), why.copy())
        held = (lo_a != lo_b) | (hi_a != hi_b)                  # 두 가정(보임/안 보임)에서 등급이 갈리는 칸만
        lo_a, hi_a = np.minimum(lo_a, lo_b), np.maximum(hi_a, hi_b)
        why_a = why_a | why_b
        why_a[held] |= WHY_BND
    if layers is not None and tr.track_id in layers:
        lay = layers[tr.track_id]
        lay["visible"] = sure_clr | (amb & vis)                 # 경계 칸은 격자 판정을 보여 준다 (확정 아님)
        lay["visible_boundary_uncertain"] = amb
    ob = flags.setdefault("obstacle_boundary", {}).setdefault("per_enemy", {})
    obstacle_grid_blk = cand & ~vis                             # 지형으로는 보이는데 격자는 막힘 → 장애물 칸 때문
    ob[tr.track_id] = {
        "candidate_cells": int(cand.sum()), "terrain_blocked_cells": int(((d <= rng) & ~vis_t).sum()),
        "box_sure_blocked": int(sure_blk.sum()), "box_sure_clear": int(sure_clr.sum()), "boundary_cells": int(amb.sum()),
        "boundary_grade_split_cells": int(held.sum()),
        "grid_pass_box_block": int((cand & vis & (s < 0)).sum()), "grid_block_box_pass": int((obstacle_grid_blk & (s > 0)).sum()),
        "box_contact": int((cand & (s == 0)).sum()),
        "grid_pass_box_sure_block": int((cand & vis & sure_blk).sum()), "grid_block_box_sure_clear": int((obstacle_grid_blk & sure_clr).sum())}
    return lo_a, hi_a, why_a


def _grade(tr, ter, X, Z, d, eye, exposed, cfg, turret, reasons, flags, own, layers, lo, hi, why):
    """보이는 칸(exposed)이 정해진 뒤의 등급 계산 (v0.7.6 _enemy 본문 그대로)."""
    zc = cfg["zones"]
    v075 = zc.get("l3_range_mode") == "max_reach"
    pol = _lost_policy(tr, zc, own)              # v0.7.8 예외 1
    hit_assumed = False
    lay = {} if v075 else None
    tag = f"적 {tr.track_id}"
    lo[exposed] = L3
    hi[exposed] = L3

    radius,hittable,s,sinfo,arc = flags["_reach"][tr.track_id]
    # 1) 탄도상 맞힐 수 있는가
    v0, grav = zc["muzzle_speed_m_s"], zc["gravity_m_s2"]
    if turret is None:
        hittable, why_hit = None, WHY_NC
        reasons.append(f"{tag}: 포탑 사양 없음 → 고저각 한계를 몰라 L1·L2 J_NOT_CONFIGURED")
    elif v0 is None or grav is None:
        hittable, why_hit = None, WHY_NC
        reasons.append(f"{tag}: 탄도 설정(muzzle_speed_m_s·gravity_m_s2) null → L1·L2 J_NOT_CONFIGURED")
    else:

        flags["tilt_widened"] = False
        if "tilt_slope_method" in zc:
            flags.setdefault("tilt_slope", {})[tr.track_id] = dict(sinfo, deg=None if not np.isfinite(s) else round(s, 3))
    if turret is not None and v0 is not None and grav is not None and "tilt_slope_method" in zc and not np.isfinite(s):
        hittable, why_hit = None, WHY_HOLD
        reasons.append(f"{tag}: 적 위치 지형 경사 계산 실패 ({sinfo.get('failure')}) → 고저각 한계 미정, L1·L2 J_HOLD (0°로 두지 않음)")
    elif turret is not None and v0 is not None and grav is not None:
        az = pol["aim_az"] if pol and pol["aim_az"] is not None else tr.muzzle_az_deg
        pmin, pmax = (None,None) if az is None else pitch_limits(az,s,sinfo,turret)
        why_hit = 0
    if hittable is None and pol is not None and pol["conservative"]:     # v0.7.8 예외 1: 탄착위치 미특정 → 가장 보수적
        hittable = np.ones(X.shape, bool)
        hit_assumed, why_hit = True, 0
        pmin = pmax = None                       # 고저각 한계를 몰라서 가정한 것이므로 보고값도 없음
        reasons.append(f"{tag}: 탄착 판정 불가(포탑 사양·탄도 설정·경사)인데 사라진 적 예외 → 전 칸 '맞힐 수 있음'으로 가정 (보수적, 실측 아님)")
        flags.setdefault("lost_track_policy", {}).setdefault(tr.track_id, {})["hittable_assumed_all"] = True
    cand = exposed if hittable is None else exposed & hittable

    if v075:                                     # 사거리 원 (최대 도달거리)
        lay.update(visible=exposed.copy(), hittable=None if hittable is None else hittable.copy())
        rc = flags.setdefault("range_circle", {})
        if hittable is None:
            lo[exposed] = NONE
            why[exposed] |= (why_hit or WHY_NC)
            lay["range_circle"] = None
            rc[tr.track_id] = {"radius_m": None, "basis": "포탑 사양·탄도 설정 없음 또는 경사 계산 실패 → 원 미정"}
            reasons.append(f"{tag}: 사거리 원 미정 (포탑 사양·탄도 설정 없음 또는 경사 계산 실패) → 보이는 칸 [NONE, L3]")
        else:
            R = float(d.max()) if hit_assumed else radius
            circle = d <= R
            out = exposed & ~circle
            lo[out] = NONE
            hi[out] = NONE
            cand = cand & circle
            excluded = 0
            if zc.get("l3_requires_hittable"):              # v0.7.8: 절대 맞힐 수 없는 칸은 L3에서도 뺀다
                unhit = exposed & ~hittable
                excluded = int((unhit & circle).sum())     # 원 밖은 이미 NONE → 새로 빠지는 칸만 센다
                lo[unhit] = NONE
                hi[unhit] = NONE
            lay["range_circle"] = circle
            rc[tr.track_id] = {"radius_m": round(R, 1), "assumed": hit_assumed, "radius_exact_m": R,
                               "pitch_limits_deg": None if pmin is None else [round(pmin, 2), round(pmax, 2)],
                               "l3_excluded_not_hittable": excluded if zc.get("l3_requires_hittable") else None,
                               "grades": bool(not zc.get("l3_requires_hittable")),
                               "basis": ("고저각 한계 안 낮은 발사각으로 맞힐 수 있는 가장 먼 칸 (추정 탄도 모델 + 지형)"
                                         + ("; 전 칸 맞힐 수 있음 가정이라 맵 전체까지 (예외 1, 실측 아님)" if hit_assumed else "")
                                         + ("; 동적 R 안에서 칸별 탄도 판정 적용" if zc.get("l3_requires_hittable") else ""))}
        cr, why_cr = _current_pitch_reach(tr, ter, eye, zc)
        flags.setdefault("current_pitch_reach", {})[tr.track_id] = {"reach_m": cr, "basis": why_cr,
                                                                     "pitch_deg": tr.gun_pitch_deg, "frame": tr.gun_pitch_frame}
        if layers is not None:
            layers[tr.track_id] = lay

    # v8.5: filter before assigning any sector, including unknown azimuth.
    checked = np.zeros_like(cand)
    blocked = np.zeros(cand.shape,np.uint8)
    if arc is not None:
        checked = cand.copy()
        blocked[checked] = collisions(ter,tr.x,tr.z,eye,X[checked],Z[checked],
                                      arc[checked],v0,grav)
        rejected = blocked != 0
        lo[rejected] = hi[rejected] = NONE
        cand = cand & ~rejected
    lay.update(trajectory_checked=checked,trajectory_collision=blocked)
    flags.setdefault("trajectory",{})[tr.track_id] = {
        "checked":int(checked.sum()), "excluded":int(np.count_nonzero(blocked)),
        "terrain":int((blocked==GROUND).sum()), "obstacle":int((blocked==OBJECT).sum()),
        "physics_available":arc is not None}
    # 2) 포구 방위 (v0.7.8 예외 1이면 인식값 대신 적→아군 정조준 가정)
    az = tr.muzzle_az_deg if pol is None or pol["aim_az"] is None else pol["aim_az"]
    if az is None:
        reasons.append(f"{tag}: 포구 방위 없음 → L1·L2 J_HOLD, L3는 가시선으로 계산")
        hi[cand] = L1
        why[cand] |= WHY_HOLD | why_hit
        return lo, hi, why
    brg = np.mod(np.degrees(np.arctan2(X - tr.x, Z - tr.z)), 360.0)
    dth = angdiff(brg, az)
    # 정조준 가정일 때는 방향이 인식값이 아니므로 앞뒤 모호성(모래시계)을 쓰지 않는다
    bidir = False if (pol is not None and pol["aim_az"] is not None) else tr.muzzle_status in ("AXIS_ONLY", "UNKNOWN")
    if bidir:
        dth = np.minimum(dth, angdiff(brg, (az + 180.0) % 360.0))

    # PREDICTED: 위치 불확실성만큼 각도 폭을 넓힌다
    widen = 0.0
    k = zc["l1_k_sigma"]
    # v0.7.8: 예외 1도 예측 위치이므로 (사용자 표의 '위치 인식 오차(PREDICTED)' L1·L2 ✅) 같은 폭만큼 넓힌다
    if tr.quality == Q.PREDICTED or pol is not None:
        flags["predicted"].append(tr.track_id)
        if tr.pos_cov is not None and k is not None:
            sig = math.sqrt(max(tr.pos_cov[0], tr.pos_cov[2], 0.0))
            widen = np.degrees(np.arctan2(k * sig, np.maximum(d, 1e-6)))
        else:
            reasons.append(f"{tag}: PREDICTED인데 위치 공분산 또는 k가 없어 위치 불확실성 확장 안 함")

    # 3) L2 선회 도달각
    horizon = zc["l2_horizon_s"]
    if turret is None or horizon is None:
        reach, why_reach = None, WHY_NC
        if horizon is None:
            reasons.append(f"{tag}: l2_horizon_s null → L2 J_NOT_CONFIGURED")
    else:
        reach = turret.yaw_rate_deg_s_per_weight * zc["l2_max_weight"] * horizon
        why_reach = 0

    # 4) L1 반각
    base = zc["base_dispersion_deg"]
    if base is None or k is None:
        alpha, why_alpha = None, WHY_NC
        reasons.append(f"{tag}: L1 반각 미정 ({'base_dispersion_deg (U-16)' if base is None else 'l1_k_sigma'} null) → L1 J_NOT_CONFIGURED")
    elif tr.muzzle_sigma_deg is None:
        alpha, why_alpha = None, WHY_HOLD
        reasons.append(f"{tag}: 포구 방위 σθ 없음 → L1 J_HOLD")
    else:
        alpha = k * tr.muzzle_sigma_deg + base
        why_alpha = 0
        flags.setdefault("alpha_deg", {})[tr.track_id] = round(float(alpha), 3)

    sector = None
    if alpha is not None:
        half = alpha + widen
        if flags.get("_point"):
            sector = dth <= half
        else:
            forward = sector_overlap(X-tr.x, Z-tr.z, brg, az, half, zc["cell_m"])
            if bidir:
                backward = sector_overlap(X-tr.x, Z-tr.z, brg, az+180, half, zc["cell_m"])
                sector = forward | backward
            else:
                sector = forward
    in_l1 = None if sector is None else cand & sector
    in_reach = None if reach is None else cand & (dth <= reach + widen)
    if v075:
        rate = None if turret is None else turret.yaw_rate_deg_s_per_weight * zc["l2_max_weight"]
        lay["l1_sector"] = sector
        lay["l2_sector"] = None if reach is None else dth <= reach + widen
        lay["turn_time_s"] = None if not rate else dth / rate
        sec = {"center_deg": round(az, 2), "center_is_assumed": bool(tr.muzzle_status=="UNKNOWN" or (pol is not None and pol["aim_az"] is not None)),
               "back_center_deg": round((az + 180.0) % 360.0, 2) if bidir else None,
               "l1_half_deg": None if alpha is None else round(float(alpha), 3),
               "l1_widen_max_deg": round(float(np.max(widen)), 3) if np.ndim(widen) else round(float(widen), 3),
               "l2_half_deg": reach, "l2_horizon_s_fixed": horizon, "direction_uncertain": bool(bidir)}
        flags.setdefault("sectors", {})[tr.track_id] = sec
        tt = flags.setdefault("turn_time_to_own_s", {})
        if own is None or own.x is None or own.z is None:
            tt[tr.track_id] = {"forward_s": None, "basis": "아군 위치 없음 → 미정"}
        elif not rate:
            tt[tr.track_id] = {"forward_s": None, "basis": "선회율 없음 → 미정"}
        else:
            b_own = math.degrees(math.atan2(own.x - tr.x, own.z - tr.z)) % 360.0
            a_f = float(angdiff(az, b_own))
            tt[tr.track_id] = {"forward_s": round(a_f / rate, 3),
                               "back_s": round((180.0 - a_f) / rate, 3) if bidir else None,
                               "basis": f"추정: 수평 선회만 ({rate:g}°/s), 고저 정렬 제외. 관측된 실제 시간 아님"}
        if bidir and alpha is not None and not flags.get("_point"):
            f1 = cand & forward
            b1 = cand & backward
            flags.setdefault("muzzle_hypotheses", {})[tr.track_id] = {
                "forward_l1_cells": int(f1.sum()), "back_l1_cells": int(b1.sum()), "both": int((f1 & b1).sum()),
                "rule": "둘 중 하나라도 해당하면 포함 (제안 C), 실제 포구 방향 아님"}
    if in_l1 is not None and in_reach is not None:
        lo[in_reach] = L2
        hi[in_reach] = L2
        lo[in_l1] = L1
        hi[in_l1] = L1
    elif in_l1 is not None:                      # L2 미정: L1 확정, 나머지 후보는 [L3, L2]
        rest = cand & ~in_l1
        hi[rest] = L2
        why[rest] |= why_reach
        lo[in_l1] = L1
        hi[in_l1] = L1
    elif in_reach is not None:                   # L1 미정: 도달각 안 [L2, L1], 밖 [L3, L1] (α가 도달각보다 클 수 있음)
        lo[in_reach] = L2
        hi[cand] = L1
        why[cand] |= why_alpha
    else:
        hi[cand] = L1
        why[cand] |= why_alpha | why_reach
    if hittable is None and zc.get("physics_unknown_keeps_lower_bound"):
        # R-01 (v0.7.6): 탄도상 맞힐 수 있는지 모르면 L1·L2를 확정하지 않는다. 하한을 '맞힐 수 없을 때'의 등급으로 낮춘다
        # (v0.7.5 원: 맞힐 수 없음 → L3, 사거리 원: 원 미정 → NONE). 상한은 그대로 (L1 가능하면 L1)
        floor = NONE if v075 else L3
        sel = cand & (lo > floor)
        lo[sel] = floor
    if hittable is None:
        why[exposed & (hi > lo)] |= why_hit
    return lo, hi, why


def _boundary_ctx(frame, cfg, cells, reasons, flags):
    """v0.7.7: 장애물 격자 규칙 기록 + 가시선 경계 처리 준비. 설정 키가 없으면 None (v0.7.6 동작)."""
    g = frame.terrain
    want = cfg.get("terrain_local", {}).get("thin_box_fill")
    fi = getattr(g, "fill_info", None)
    if fi is not None and "surface" in fi:
        flags["obstacle_grid"] = {"source":"DSM","cell_m":g.cell_m,
            "coverage":float(np.mean(fi["coverage"])) if "coverage" in fi else None}
        return None
    got = None if fi is None else fi.get("rule")
    if want is not None or fi is not None:
        og = {"config_rule": want, "grid_rule": got, "source": g.source}
        if fi is not None:
            og.update(boxes_supplemented=fi["boxes_supplemented"], standalone_cells_added=fi["standalone_cells_added"],
                      net_cells_added=fi["net_cells_added"], skipped=fi["skipped"])
        flags["obstacle_grid"] = og
        if g.source != "local":
            reasons.append("장애물 격자: 외부 격자(source interface)라 원본 상자가 없음 → 얇은 상자 보완 불가, 받은 격자 그대로")
        elif want != got:
            reasons.append(f"장애물 격자: 설정 규칙 {want}와 받은 격자 규칙 {got}가 다름 → 받은 격자 그대로 씀")
    ob = cfg["zones"].get("obstacle_boundary")
    if ob is None:
        return None
    info = {"method": ob["method"], "margin_m": ob["margin_m"], "offset_applied_m": cells * g.cell_m, "offset_cells": cells}
    flags["obstacle_boundary"] = info
    if g.source != "local" or g.boxes is None:
        info["applied"] = False
        reasons.append("장애물 경계: 원본 상자 없음(외부 격자 또는 상자 미기록) → 연속 좌표 대조 못 함, 격자 가시선 그대로")
        return None
    info["applied"] = True
    sh = cells * g.cell_m                       # 격자에 실제 적용한 이동량 (칸 단위로 반올림된 값)
    boxes = [(b[0] + sh, b[1] + sh, b[2], b[3]) for b in g.boxes]
    info["n_boxes"] = len(boxes)
    return {"boxes": boxes, "margin_m": float(ob["margin_m"])}


def compute_threat(frame, cfg: dict, obstacle_offset_x_m=None) -> ThreatGrid:
    """obstacle_offset_x_m: 보정 전후 비교용 덮어쓰기 (None = 설정값)."""
    require_zones(cfg)
    zc = cfg["zones"]
    cell = zc["cell_m"]
    ox, oz, nx, nz = _shape(cfg, frame)
    xs = ox + (np.arange(nx) + 0.5) * cell
    zs = oz + (np.arange(nz) + 0.5) * cell
    X, Z = np.meshgrid(xs, zs)
    shape = X.shape
    q = frame.quality
    reasons = []
    flags = {"tilt_widened": False, "predicted": [], "versus_unverified": q.mode == "versus",
             "obstacle_offset_cells": 0, "undecided_both": 0}
    if q.mode == "versus":
        reasons.append("versus 모드 위협 구역: 실제 versus 로그로 미검증 (A-15)")
    iq = {"terrain": q.terrain.value, "turret": q.turret.value, "own_pose": q.own_pose.value,
          "tracks": {k: v.value for k, v in q.tracks.items()}}
    lower = np.zeros(shape, np.int8)
    upper = np.zeros(shape, np.int8)
    cause = np.full(shape, -1, np.int16)
    occupied = np.zeros(shape, bool)
    whymask = np.zeros(shape, np.int8)
    enemy_ids = [t.track_id for t in frame.tracks]
    layers = {}

    def finish():
        flags.pop("_reach", None)
        und = upper > lower
        hold = (whymask & (WHY_HOLD | WHY_BND)) != 0
        level = np.where(und, np.where(hold, CODE[J_HOLD], CODE[J_NOT_CONFIGURED]), lower).astype(np.int8)
        flags["undecided_both"] = int(np.count_nonzero(und & hold & ((whymask & WHY_NC) != 0)))
        if "obstacle_boundary" in flags:
            bnd = und & ((whymask & WHY_BND) != 0)
            flags["obstacle_boundary"]["held_cells"] = int(np.count_nonzero(bnd))
            flags["obstacle_boundary"]["held_boundary_only_cells"] = int(np.count_nonzero(bnd & ((whymask & (WHY_HOLD | WHY_NC)) == 0)))
            if bnd.any():
                reasons.append(f"장애물 경계: 가시 여부를 확정 못 하는 칸 중 최종 등급이 갈리는 {int(np.count_nonzero(bnd))}칸 J_HOLD "
                               f"(경계 여유 {flags['obstacle_boundary']['margin_m']} m, 적용 보정 {flags['obstacle_boundary']['offset_applied_m']} m)")
        return ThreatGrid(frame.episode, frame.t, cfg.get("param_version"), q.mode, cell, (ox, oz), nx, nz,
                          level, lower, upper, cause, occupied, enemy_ids, reasons, iq, flags, layers)

    if frame.terrain is None or q.terrain != Q.OK:
        upper[:] = L1
        whymask[:] = WHY_HOLD
        reasons.append(f"지형 품질 {q.terrain.value} → 전체 J_HOLD")
        return finish()
    ter, cells = terrain_for_zones(frame, cfg, obstacle_offset_x_m)
    flags["obstacle_offset_cells"] = cells
    off_m, map_id, basis = obstacle_offset(frame, cfg, obstacle_offset_x_m)
    flags["obstacle_offset_m"] = off_m
    flags["map_id"] = map_id
    flags["obstacle_offset_basis"] = basis
    undecided = map_id is not None and zc.get("obstacle_offset_by_map", {}).get("maps", {}).get(map_id, {}).get("offset_x_m", 0) is None
    flags["obstacle_offset_undecided"] = undecided
    if "obstacle_offset_by_map" in zc and (map_id is None or undecided) and frame.terrain.source == "local" and obstacle_offset_x_m is None:
        reasons.append(f"장애물 보정: {basis}")
    bi, bj, inside = ter.idx(X, Z)
    occupied[:] = inside & ter.b[bi, bj]
    bctx = _boundary_ctx(frame, cfg, cells, reasons, flags)
    if not frame.tracks:
        reasons.append("적 트랙 없음 → 알려진 위협 없음 (탐지하지 못한 적은 이 격자에 나타나지 않는다)")
        return finish()

    per = []
    for ei, tr in enumerate(frame.tracks):
        lo, hi, why = _enemy(tr, ter, X, Z, cfg, frame.turret, reasons, flags, frame.own, layers, bctx)
        per.append((lo, hi, why))
        score_new = lo.astype(np.int16) * 4 + hi
        score_old = lower.astype(np.int16) * 4 + upper
        cause = np.where(score_new > score_old, ei, cause).astype(np.int16)
        lower = np.maximum(lower, lo)
        upper = np.maximum(upper, hi)
    for lo, hi, why in per:              # 미정 원인: 최종 하한을 넘을 수 있는 적만
        whymask |= np.where((hi > lower) & (hi > lo), why, 0).astype(np.int8)
    return finish()


def sector_overlap(dx,dz,brg,az,half,cell):
    """Does any part of the square intersect the angular sector?
    Unwrap corner angles around the center, including across north."""
    r = cell/2
    delta = (az-brg+180)%360-180
    left = np.zeros_like(brg)
    right = np.zeros_like(brg)
    for sx,sz in ((-r,-r),(-r,r),(r,-r),(r,r)):
        # Angle from the center ray to a corner via cross and dot products.
        turn = np.degrees(np.arctan2(dz*sx-dx*sz,dx*(dx+sx)+dz*(dz+sz)))
        left = np.minimum(left,turn)
        right = np.maximum(right,turn)
    dist = np.minimum(np.abs(delta-left),np.abs(delta-right))
    dist = np.minimum(dist,360-np.maximum(np.abs(delta-left),np.abs(delta-right)))
    return ((np.abs(dx)<r)&(np.abs(dz)<r)) | ((delta>=left)&(delta<=right)) | (dist<=half+1e-10)


def direct_los(ter,x,z,eye,tx,tz,target_height):
    """Check each crossed DSM interval along the actual point-to-point line."""
    dx,dz = tx-x,tz-z
    cuts = [np.array([0.,1.])]
    for origin,n,start,delta in [(ter.ox,ter.nx,x,dx),(ter.oz,ter.nz,z,dz)]:
        if delta:
            cuts.append((origin+np.arange(1,n)*ter.c-start)/delta)
    ts = np.concatenate(cuts)
    t = np.unique(ts[(ts>=0)&(ts<=1)])
    mid = (t[1:]+t[:-1])/2
    i,j,inside = ter.idx(x+dx*mid,z+dz*mid)
    h = eye + (float(ter.height(tx,tz))+target_height-eye)*t
    surface = getattr(ter,'surface',ter.h)[i,j]
    return bool(np.all(inside & ~ter.b[i,j] & (np.minimum(h[:-1],h[1:])>=surface)))


def own_point(frame,ter,cfg):
    """Single-track simulation. Reuse grading but no grid rounding, angular
    padding, radial LOS sampling, or map-derived radius cut-off."""
    own = frame.own
    if len(frame.tracks)!=1 or not bool(ter.idx(own.x,own.z)[2]):
        return dict(level=J_HOLD,reason="아군 좌표 또는 단일 트랙 확인 불가")
    flags = {"_point":True,"predicted":[]}
    reasons = []
    lo,hi,why = _enemy(frame.tracks[0],ter,np.array([[own.x]]),np.array([[own.z]]),
                       cfg,frame.turret,reasons,flags,own)
    a,b = int(lo.item()),int(hi.item())
    level = NAMES[a] if a==b else (J_HOLD if why.item() & (WHY_HOLD|WHY_BND) else J_NOT_CONFIGURED)
    return dict(x=own.x,z=own.z,level=level,lower=NAMES[a],upper=NAMES[b],reasons=reasons,
                trajectory=flags.get('trajectory',{}).get(frame.tracks[0].track_id))


def pitch_limits(bearing,slope,info,turret):
    """World elevation bounds at each world bearing. Local pitch is relative
    to the fitted plane, so sin(local pitch) = normal dot unit barrel vector.
    Use the forward, non-inverted branch for the simulator's terrain."""
    uphill = info.get("uphill_az_deg")
    if uphill is None and abs(slope)>1e-9:
        raise ValueError("방위별 보정에는 경사 방향이 있는 plane_fit이 필요합니다.")
    tilt = np.radians(slope)
    q = np.tan(tilt)*np.cos(np.radians(np.asarray(bearing)-(uphill or 0.0)))
    offset = np.arctan(q)
    scale = np.cos(offset)/np.cos(tilt)
    def world(local):
        arg = np.sin(np.radians(local))*scale
        return np.degrees(offset+np.arcsin(np.clip(arg,-1,1)))
    return world(turret.pitch_min_deg),world(turret.pitch_max_deg)


def reach_map(ter,x,z,X,Z,zc,turret,*,directional=True,with_arc=False):
    slope,info = _tilt_slope(ter,x,z,zc)
    v,g = zc['muzzle_speed_m_s'],zc['gravity_m_s2']
    if turret is None or v is None or g is None or not np.isfinite(slope):
        result = (None,None,slope,info)
        return result+(None,) if with_arc else result
    d = np.hypot(X-x,Z-z)
    dh = ter.height(X,Z) - (ter.height(x,z)+zc['eye_height_m'])
    low,_ = ballistic_angles(d,dh,v,g)
    high,_ = ballistic_angles(d,dh+2*zc['target_height_m'],v,g)
    envelope = np.isfinite(low) & (low <= turret.pitch_max_deg+slope) & (
        np.isnan(high) | (high >= turret.pitch_min_deg-slope))
    info["los_envelope_m"] = float(d[envelope].max(initial=0))
    hit = envelope
    if directional:
        bearing = np.degrees(np.arctan2(X-x,Z-z))
        lower,upper = pitch_limits(bearing,slope,info,turret)
        hit = np.isfinite(low) & (low <= upper) & (np.isnan(high) | (high >= lower))
    result = (float(d[hit].max(initial=0)),hit,slope,info)
    if not with_arc:
        return result
    if not directional:
        raise ValueError("Simulation collision requires directional limits")
    # Within the low-angle family, the highest path reaching the target
    # is also highest at every intermediate position. Clip to the vertex
    # of target height vs. tan(pitch) if the target top is unreachable.
    peak = np.degrees(np.arctan2(v*v,g*d))
    top = np.where(np.isfinite(high),high,peak)
    arc = np.tan(np.radians(np.minimum(top,upper)))
    return result+(arc,)
