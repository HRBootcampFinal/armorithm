"""L1·L2·L3 위협 구역 격자 (C1.04). 입력은 InputFrame뿐이다. GT·평가 코드를 쓰지 않는다.

칸 = 아군이 있을 수 있는 후보 위치. 적 1대에 대한 단계 (높을수록 위험)
  L1  조준 구역: |방위(적→칸) − θm| ≤ α + 가시선 + 탄도상 맞힐 수 있음
      α = k·σθ + base_dispersion_deg (PREDICTED면 + atan(k·σpos / d))
  L2  L1이 아니면서 |Δθ| ≤ 선회율 × l2_max_weight × l2_horizon_s (PREDICTED면 같은 폭만큼 넓힘)
      + 가시선 + 탄도상 맞힐 수 있음
  L3  가시선 있음 + max_range_m 안
  NONE 가시선 없음 또는 max_range_m 밖
원거리 모래시계 (v0.7.0, 사용자 결정 2026-12-17, 설정 zones.far_muzzle_bidirectional_min_dist_m)
  원거리(아군-적 거리 ≥ 이 값, 150 m)에서는 인식 해상도가 낮아 포구가 차체 앞쪽인지
  뒤쪽인지 구분하지 못한다. 값은 원거리 시나리오 기준과 같지만 zones는 scenario 모듈을 쓰지 않으므로 설정으로 따로 둔다. 그래서 포구 방위 θm과 θm + 180° 둘 다 실제 포구일 수 있다고 보고
  Δθ = min(|방위 − θm|, |방위 − (θm + 180°)|)로 L1·L2를 판정한다 → L1이 적을 꼭짓점으로 한 맞선 두 부채꼴(모래시계).
  L2 선회 도달각도 두 방향 모두에서 잰다. 아군 위치를 모르면(시나리오 구분 불가) 보수적으로 모래시계를 쓴다.
  키가 없거나 null이면 예전처럼 한 방향만 본다 (v0.6.0 이하 설정).
원거리 모래시계 조건 변경 (v0.7.3, 사용자 결정 2026-12-17, 사용자 그림 '시야 접선')
  아군 눈에서 적 포탑(반지름 r의 원)에 그은 두 접선 사이에 포신 축이 들어오면(= 아군이 적을 정면 또는 후면에서 봄)
  포신이 앞인지 뒤인지 구분하지 못한다고 본다. 포신 축과 시선(적→아군)의 각도 차를 a라 하면
    a' = min(a, 180° − a) ≤ asin(r / d)  (d = 아군-적 거리)
  모래시계는 다음이 모두 확인될 때만 쓴다. 그 밖에는 포구 한 방향으로만 판정하고 사유를 남긴다.
    ① 아군 위치가 있다 (없으면 거리 확인 불가 → 한 방향)  ② d ≥ far_muzzle_bidirectional_min_dist_m (원거리 기준 거리)
    ③ zones.far_muzzle_ambiguity_turret_radius_m(r)가 정해져 있다 (null이면 판정 불가 → 한 방향)  ④ 위 접선 조건
  r 키가 아예 없는 설정(v0.7.0~v0.7.2)은 그 판의 동작(거리만 보고, 아군 위치 없으면 모래시계)을 그대로 재현한다.
'탄도상 맞힐 수 있음': 표적 몸체 높이 구간 [지면, 지면 + 2 × target_height_m] 중 한 곳이라도 탄도 모델의
  낮은 쪽 발사각이 적 고저각 한계 안 (보수적: 표적 중심만 보면 평지에서 약 14 m 안이 '맞힐 수 없음'이 되어
  적 바로 옆이 안전지대가 된다). 높은 쪽 발사각(약 75° 이상)은 한계 밖이라 보지 않는다.
  적 차체 기울기는 입력에 없으므로(트랙에 없음) 적 위치 주변 지형 최대 경사 s만큼 한계를 넓힌다
  [pitch_min − s, pitch_max + s] (보수적 = L1·L2를 넓게). flags.tilt_widened에 표시.

v0.7.5 (사용자 결정 2026-12-18, 설정 zones.l3_range_mode = "max_reach"일 때만. 키가 없으면 v0.7.4 이하 동작 그대로)
  사거리 원: 적마다 반지름 R = 고저각 한계(지형 경사만큼 넓힘) 안의 낮은 발사각으로 표적 몸체 어딘가를 맞힐 수 있는 칸 중
    가장 먼 칸까지 거리 (지형 높이를 반영한 칸별 탄도 판정의 최댓값. 원은 모든 방향의 도달을 보장하지 않는 근사다).
    L3 = 보임 + max_range_m 안 + R 안. 보이지만 R 밖이면 NONE. R을 계산할 수 없으면(포탑 사양·탄도 설정 없음) 보이는 칸은 [NONE, L3] 미정.
    R이 max_range_m(가시선 계산 상한 190 m)에 닿으면 flags.range_circle에 truncated=True (원이 상한에 잘렸을 수 있음).
  현재 각도 도달거리: 트랙에 gun_pitch_deg와 기준 "world"가 있을 때만 포구 방위로 탄을 따라가 지면 도달 거리를 계산해
    flags.current_pitch_reach에 남긴다 (등급에는 쓰지 않음). 없으면 미정 사유. 0°를 채우지 않는다.
  L2는 고정 l2_horizon_s 그대로 (사용자 결정. v0.7.6까지 2 s, v0.7.7 1.5 s. 반각 = 선회율 × l2_max_weight × l2_horizon_s). 추가 출력만: 칸별 예상 수평 선회시간 layers[id]["turn_time_s"],
    적 포구가 지금 아군 방향을 향하는 예상 시간 flags.turn_time_to_own_s (추정: 수평 선회만, 고저 정렬 제외. 관측된 실제 시간이 아님)
  분리 출력 layers[적 id]: range_circle, visible, hittable, l1_sector, l2_sector, turn_time_s (최종 level과 따로 볼 수 있게).
    flags.sectors[적 id]: 중심 방위, L1 반각, L2 반각, 모래시계면 뒤쪽 중심. flags.muzzle_hypotheses: 모래시계일 때 앞·뒤 가설별 L1 칸 수
    (두 가설 중 하나라도 해당하면 포함, 방향 불확실 표시. 실제 포구 방향처럼 쓰지 않는다)

판단할 수 없는 칸 (구간으로 계산해 정한다)
  적마다 칸의 단계를 [하한, 상한]으로 낸다. 확정이면 하한 = 상한.
  여러 적: 하한 = 적별 하한의 최댓값, 상한 = 적별 상한의 최댓값.
  하한 = 상한 → 그 단계. 하한 < 상한 → 미정. 미정을 만든 적(그 적의 상한 > 최종 하한)의 원인을 본다.
    입력 문제(트랙 품질, 포구 방위·σθ 없음, 지형) → J_HOLD
    설정 미정(null)·포탑 사양 없음만 → J_NOT_CONFIGURED
    둘 다 → J_HOLD (입력 문제 우선). undecided_both 개수를 flags에 남긴다 (명세에 규칙이 없는 부분, 보고 대상).
  하한·상한은 따로 남는다 → 'J_HOLD지만 적어도 L3' 같은 정보를 잃지 않는다.

v0.7.7 (2026-12-18, 설정 키가 있을 때만. 없으면 v0.7.6 동작 그대로)
  terrain_local.thin_box_fill: 장애물 칸 규칙 (inputs/terrain_adapter.grid_from_local). 칸이 0개인 축만 한 칸 보완. flags.obstacle_grid에 기록.
  zones.obstacle_boundary: 지형만으로 보이는 사거리 안 칸에서, 적→칸 중심 선분과 상자(실제 적용 보정만큼 이동)를 연속 좌표로 대조
    (zones/boundary.py). 확실 차폐 → 안 보임, 확실 통과 → 보임, 경계(|s| ≤ margin) → 보임·안 보임 두 가정으로 등급을 각각 계산해
    하한 = 작은 쪽, 상한 = 큰 쪽. 두 가정의 등급이 다르면 미정 원인 WHY_BND → J_HOLD (입력 문제와 같은 우선순위, 다중 적 통합 뒤
    남을 때만). 지형 차폐 칸·사거리 밖 칸은 대조하지 않는다. 원본 상자가 없는 외부 격자는 격자 가시선 그대로.
    flags.obstacle_boundary: 적용 방식·여유·적용 보정, 적별 진단(확실 차폐·통과·경계 칸, 격자/상자 불일치), held_cells, held_boundary_only_cells.
    layers[id]["visible"]은 확실히 보임 + 경계 칸의 격자 판정, layers[id]["visible_boundary_uncertain"] = 경계 칸.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from ..config import require_zones
from ..quality import Q
from . import boundary as _bnd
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
    return Terrain(g.heights, blocked, g.origin_x, g.origin_z, g.cell_m), cells


def _bidirectional(tr, own, zc, tag, reasons, flags) -> bool:
    """원거리 모래시계 적용 여부 (모듈 설명 참조)."""
    dmin = zc.get("far_muzzle_bidirectional_min_dist_m")
    if dmin is None:
        return False
    if "far_muzzle_ambiguity_turret_radius_m" in zc:          # v0.7.3 이후 규칙
        return _bidirectional_tangent(tr, own, zc, dmin, tag, reasons, flags)
    if own is None or own.x is None or own.z is None:
        reasons.append(f"{tag}: 아군 위치 없음 → 시나리오 구분 불가, 포구 앞뒤 양방향(모래시계)으로 판정 (보수적)")
        flags.setdefault("muzzle_bidirectional", {})[tr.track_id] = "own_unknown"
        return True
    d = math.hypot(tr.x - own.x, tr.z - own.z)
    if d >= dmin:
        flags.setdefault("muzzle_bidirectional", {})[tr.track_id] = round(d, 1)
        return True
    return False


def _bidirectional_tangent(tr, own, zc, dmin, tag, reasons, flags) -> bool:
    """v0.7.3: 원거리 기준 거리 이상 확인 + 시야 접선 사이에 포신 축이 있을 때만 모래시계. 그 밖은 한 방향."""
    fl = flags.setdefault("muzzle_one_direction", {})
    if own is None or own.x is None or own.z is None:
        reasons.append(f"{tag}: 아군 위치 없음 → 거리 확인 불가, 포구 한 방향으로 판정")
        fl[tr.track_id] = "own_unknown"
        return False
    d = math.hypot(tr.x - own.x, tr.z - own.z)
    if d < dmin:
        return False
    r = zc["far_muzzle_ambiguity_turret_radius_m"]
    if r is None:
        reasons.append(f"{tag}: 원거리({d:.0f} m)지만 포탑 반지름 미정(null) → 정면·후면 판정 불가, 포구 한 방향으로 판정")
        fl[tr.track_id] = "radius_null"
        return False
    los = math.degrees(math.atan2(own.x - tr.x, own.z - tr.z)) % 360.0      # 적 → 아군 시선 방위
    a = float(angdiff(tr.muzzle_az_deg, los))
    aspect = min(a, 180.0 - a)                                              # 포신 축(앞뒤 구분 없음)과 시선의 각도
    half = math.degrees(math.asin(min(1.0, r / d)))                         # 두 접선 사이 반각
    if aspect <= half:
        reasons.append(f"{tag}: 원거리 {d:.0f} m, 포신 축이 시야 접선 사이(축-시선 {aspect:.2f}° ≤ {half:.2f}°, "
                       f"{'정면' if a <= 90 else '후면'}) → 포구 앞뒤 구분 불가, 모래시계")
        flags.setdefault("muzzle_bidirectional", {})[tr.track_id] = {"dist_m": round(d, 1), "aspect_deg": round(aspect, 3),
                                                                     "half_angle_deg": round(half, 3)}
        return True
    fl[tr.track_id] = {"dist_m": round(d, 1), "aspect_deg": round(aspect, 3), "half_angle_deg": round(half, 3)}
    return False

TILT_METHODS = ("local_max", "plane_fit", "plane_fit_capped", "zero")


def _tilt_slope(ter, x, z, zc):
    """적 차체 기울기 대신 쓰는 지형 경사 s (고저각 한계를 [min − s, max + s]로 넓힘). 반환 (s 또는 nan, 정보).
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
    while d <= 1000.0:
        x, z = tr.x + d * math.sin(az), tr.z + d * math.cos(az)
        gh = float(ter.height(x, z))
        if not np.isfinite(gh):
            return None, f"맵 경계에서 잘림 (도달거리 {d - step:.1f} m 이상)"
        if eye + d * math.tan(th) - g * d * d / c2 <= gh:
            return round(d, 1), "계산 (추정 탄도 모델)"
        d += step
    return None, "1000 m 안에서 지면 도달 없음"


def _enemy(tr, ter, X, Z, cfg, turret, reasons, flags, own=None, layers=None, bctx=None):
    """적 1대 → (하한, 상한, 미정 원인 비트) 배열.
    bctx (v0.7.7)가 있으면 장애물 차폐를 상자와 연속 좌표로 대조하고, 경계 칸은 보임·안 보임 두 가정의 등급을 하한·상한에 넣는다."""
    zc = cfg["zones"]
    shape = X.shape
    tag = f"적 {tr.track_id}"
    lo = np.zeros(shape, np.int8)
    hi = np.zeros(shape, np.int8)
    why = np.zeros(shape, np.int8)
    if tr.quality in HOLD_TRACK_Q or tr.x is None or tr.z is None:
        hi[:] = L1
        why[:] = WHY_HOLD
        reasons.append(f"{tag}: 트랙 {tr.quality.value}{' (위치 없음)' if tr.x is None else ''} → 그 적의 구역 전체 J_HOLD")
        return lo, hi, why
    ground = float(ter.height(tr.x, tr.z))
    if not np.isfinite(ground):
        hi[:] = L1
        why[:] = WHY_HOLD
        reasons.append(f"{tag}: 위치 ({tr.x:.1f}, {tr.z:.1f})가 지형 격자 밖 → J_HOLD")
        return lo, hi, why
    rng = zc["max_range_m"]
    eye = ground + zc["eye_height_m"]
    d = np.hypot(X - tr.x, Z - tr.z)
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
    if amb.any():
        lo_b, hi_b, why_b = _grade(tr, ter, X, Z, d, eye, exp_lo, cfg, turret, [], {"predicted": []}, own, None,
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
    lay = {} if v075 else None
    tag = f"적 {tr.track_id}"
    rng = zc["max_range_m"]
    lo[exposed] = L3
    hi[exposed] = L3

    # 1) 탄도상 맞힐 수 있는가
    v0, grav = zc["muzzle_speed_m_s"], zc["gravity_m_s2"]
    if turret is None:
        hittable, why_hit = None, WHY_NC
        reasons.append(f"{tag}: 포탑 사양 없음 → 고저각 한계를 몰라 L1·L2 J_NOT_CONFIGURED")
    elif v0 is None or grav is None:
        hittable, why_hit = None, WHY_NC
        reasons.append(f"{tag}: 탄도 설정(muzzle_speed_m_s·gravity_m_s2) null → L1·L2 J_NOT_CONFIGURED")
    else:
        s, sinfo = _tilt_slope(ter, tr.x, tr.z, zc)
        flags["tilt_widened"] = True
        if "tilt_slope_method" in zc:
            flags.setdefault("tilt_slope", {})[tr.track_id] = dict(sinfo, deg=None if not np.isfinite(s) else round(s, 3))
        flags.setdefault("enemy_tilt_margin_deg", {})[tr.track_id] = round(s, 2) if np.isfinite(s) else None
    if turret is not None and v0 is not None and grav is not None and "tilt_slope_method" in zc and not np.isfinite(s):
        hittable, why_hit = None, WHY_HOLD
        reasons.append(f"{tag}: 적 위치 지형 경사 계산 실패 ({sinfo.get('failure')}) → 고저각 한계 미정, L1·L2 J_HOLD (0°로 두지 않음)")
    elif turret is not None and v0 is not None and grav is not None:
        # 표적 몸체를 지면 ~ 2 × target_height_m로 보고, 그 높이 구간 중 한 곳이라도 맞힐 수 있으면 맞힐 수 있음 (보수적)
        ground_t = ter.height(X, Z)
        a_bot, _ = ballistic_angles(d, ground_t - eye, v0, grav)
        a_top, _ = ballistic_angles(d, ground_t + 2 * zc["target_height_m"] - eye, v0, grav)
        a_top = np.where(np.isnan(a_top), np.inf, a_top)        # 위쪽이 닿지 않으면 필요한 각이 한계 위
        pmin, pmax = turret.pitch_min_deg - s, turret.pitch_max_deg + s
        with np.errstate(invalid="ignore"):
            hittable = np.isfinite(a_bot) & (a_bot <= pmax) & (a_top >= pmin)
        why_hit = 0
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
            within = hittable & (d <= rng)
            R = float(d[within].max()) if within.any() else 0.0
            circle = d <= R
            out = exposed & ~circle
            lo[out] = NONE
            hi[out] = NONE
            cand = cand & circle
            lay["range_circle"] = circle
            rc[tr.track_id] = {"radius_m": round(R, 1), "truncated_by_max_range": bool(R >= rng - zc["cell_m"]),
                               "max_range_m": rng, "pitch_limits_deg": [round(pmin, 2), round(pmax, 2)],
                               "basis": "고저각 한계 안 낮은 발사각으로 맞힐 수 있는 가장 먼 칸 (추정 탄도 모델 + 지형)"}
        cr, why_cr = _current_pitch_reach(tr, ter, eye, zc)
        flags.setdefault("current_pitch_reach", {})[tr.track_id] = {"reach_m": cr, "basis": why_cr,
                                                                     "pitch_deg": tr.gun_pitch_deg, "frame": tr.gun_pitch_frame}
        if layers is not None:
            layers[tr.track_id] = lay

    # 2) 포구 방위
    if tr.muzzle_az_deg is None:
        reasons.append(f"{tag}: 포구 방위 없음 → L1·L2 J_HOLD, L3는 가시선으로 계산")
        hi[cand] = L1
        why[cand] |= WHY_HOLD | why_hit
        return lo, hi, why
    brg = np.mod(np.degrees(np.arctan2(X - tr.x, Z - tr.z)), 360.0)
    dth = angdiff(brg, tr.muzzle_az_deg)
    dth_fwd = dth
    bidir = _bidirectional(tr, own, zc, tag, reasons, flags)
    if bidir:
        dth = np.minimum(dth, angdiff(brg, (tr.muzzle_az_deg + 180.0) % 360.0))

    # PREDICTED: 위치 불확실성만큼 각도 폭을 넓힌다
    widen = 0.0
    k = zc["l1_k_sigma"]
    if tr.quality == Q.PREDICTED:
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

    in_l1 = None if alpha is None else cand & (dth <= alpha + widen)
    in_reach = None if reach is None else cand & (dth <= reach + widen)
    if v075:
        rate = None if turret is None else turret.yaw_rate_deg_s_per_weight * zc["l2_max_weight"]
        lay["l1_sector"] = None if alpha is None else dth <= alpha + widen
        lay["l2_sector"] = None if reach is None else dth <= reach + widen
        lay["turn_time_s"] = None if not rate else dth / rate
        sec = {"center_deg": round(tr.muzzle_az_deg, 2), "back_center_deg": round((tr.muzzle_az_deg + 180.0) % 360.0, 2) if bidir else None,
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
            a_f = float(angdiff(tr.muzzle_az_deg, b_own))
            tt[tr.track_id] = {"forward_s": round(a_f / rate, 3),
                               "back_s": round((180.0 - a_f) / rate, 3) if bidir else None,
                               "basis": f"추정: 수평 선회만 ({rate:g}°/s), 고저 정렬 제외. 관측된 실제 시간 아님"}
        if bidir and alpha is not None:
            f1 = cand & (dth_fwd <= alpha + widen)
            b1 = cand & (angdiff(brg, (tr.muzzle_az_deg + 180.0) % 360.0) <= alpha + widen)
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
