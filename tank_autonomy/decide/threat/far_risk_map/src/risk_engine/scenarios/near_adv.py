"""THR-005 근거리 유리·불리 판단 (C1.04). 새 모듈. 기존 위협 구역(zones)·설정은 바꾸지 않고 그 출력을 입력으로 쓴다.

설계: docs/C1.04_근거리_유불리모델_학습방식_설계_v0.1.md
입력: InputFrame(운용 때 받는 값만) + 같은 프레임의 ThreatGrid(compute_threat 출력) + 직전 프레임 적 포구 방위(선택).
GT·정답 생성 코드(verification/near_adv)를 쓰지 않는다.

판정 순서
  1. 차단 조건 (가중치 밖)
     - 아군 자세·지형·포탑 사양이 없음, 적 트랙 품질 불량 → J_HOLD
     - scenario.classify_scenario(거리)가 NEAR가 아님 → J_NOT_COMPARABLE
  2. 점수 s = b + Σ w_k · (x_k − μ_k) / σ_k   (가중치·정규화 값은 config/near_adv.json, 합성 교전 정답으로 학습)
     s > adv_threshold → ADV, 그 밖 → DISADV.  |s − adv_threshold| < even_band → EVEN (기본 문턱 0, even_band 0 = EVEN 없음)
     가중치가 null이면 J_NOT_CONFIGURED (임의로 채우지 않는다)
  3. 기준 모델 baseline (비교용): 아군 첫 발 시간 + margin < 적 조준 시간 → ADV
출력: AdvResult(state, score, baseline, features, reasons)
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from scenario import NEAR, SCENARIO_SPLIT_M, classify_scenario

from ..quality import Q
from ..zones.los import ballistic_angles, viewshed

ADV, DISADV, EVEN = "ADV", "DISADV", "EVEN"
J_HOLD, J_NOT_COMPARABLE, J_NOT_CONFIGURED = "J_HOLD", "J_NOT_COMPARABLE", "J_NOT_CONFIGURED"
SPLIT_M = SCENARIO_SPLIT_M   # 근거리 기준의 유일한 출처는 src/scenario
BAD_TRACK_Q = {Q.LOST, Q.STALE, Q.INVALID, Q.FROZEN, Q.LOW_CONF, Q.MISSING, Q.NOT_AVAILABLE,
               Q.OUT_OF_ORDER, Q.DUPLICATE, Q.CROSS_EPISODE, Q.NOT_RECEIVED, Q.INIT_PENDING}
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
DEFAULT_PATH = os.path.join(ROOT, "config", "near_adv.json")

FEATURES = ("dist_m", "enemy_off_deg", "enemy_closing_deg_s", "enemy_aim_time_s",
            "own_yaw_rem_deg", "own_pitch_rem_deg", "own_reload_rem_s", "own_fire_time_s",
            "eng_upper", "eng_lower", "own_los", "own_reach", "cover_dist_m",
            "enemy_speed", "enemy_closing_speed", "time_margin_s")


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def bearing(x0, z0, x1, z1):
    return math.degrees(math.atan2(x1 - x0, z1 - z0)) % 360.0


@dataclass
class AdvResult:
    state: str
    score: Optional[float] = None
    baseline: Optional[str] = None
    features: dict = field(default_factory=dict)
    reasons: list = field(default_factory=list)


def load_params(path: str = DEFAULT_PATH) -> dict:
    with open(path, encoding="utf-8") as f:
        p = json.load(f)
    if p.get("schema") != "c104.near_adv/1":
        raise ValueError("near_adv 설정 schema가 아님")
    return p


def features(frame, grid, ter, cfg: dict, params: dict, prev_muzzle_az: Optional[float] = None,
             prev_dt: Optional[float] = None, own_reload_rem_s: Optional[float] = None) -> dict:
    """운용 입력만으로 feature를 계산한다. ter = 엔진 지형(terrain_for_zones 결과, 시선 eye_height_m 2.7)."""
    own, tr = frame.own, frame.tracks[0]
    zc, tu = cfg["zones"], frame.turret
    fp = params["feature_params"]
    d = math.hypot(tr.x - own.x, tr.z - own.z)
    b_e2o = bearing(tr.x, tr.z, own.x, own.z)
    b_o2e = (b_e2o + 180.0) % 360.0
    tol_deg = math.degrees(math.atan(fp["body_half_width_m"] / max(d, 1.0)))
    off = abs(wrap180(tr.muzzle_az_deg - b_e2o))
    closing = 0.0
    if prev_muzzle_az is not None and prev_dt:
        off_prev = abs(wrap180(prev_muzzle_az - b_e2o))
        closing = (off_prev - off) / prev_dt
    enemy_aim_t = max(0.0, off - tol_deg) / fp["enemy_yaw_rate_deg_s"]
    yaw_rem = abs(wrap180(own.turret_az_deg - b_o2e))
    g_own = float(ter.height(own.x, own.z))
    g_en = float(ter.height(tr.x, tr.z))
    lo, _ = ballistic_angles(np.array([d]), np.array([g_en + zc["target_height_m"] - (g_own + zc["eye_height_m"])]),
                             zc["muzzle_speed_m_s"], zc["gravity_m_s2"])
    want_pitch = float(lo[0])
    reach = math.isfinite(want_pitch) and tu.pitch_min_deg <= want_pitch <= tu.pitch_max_deg
    pitch_rem = abs(want_pitch - own.gun_pitch_deg) if math.isfinite(want_pitch) else 15.0
    if own_reload_rem_s is None:
        own_reload_rem_s = 0.0
        if frame.shots:
            own_reload_rem_s = max(0.0, fp["reload_s"] - (frame.t - frame.shots[-1].t_recv))
    own_fire_t = max(yaw_rem / tu.yaw_rate_deg_s_per_weight, pitch_rem / tu.pitch_rate_deg_s, own_reload_rem_s)
    ij = grid.ij(own.x, own.z)
    up = int(grid.upper[ij]) if ij else 0
    lw = int(grid.lower[ij]) if ij else 0
    los = bool(viewshed(ter, own.x, own.z, g_own + zc["eye_height_m"], zc["target_height_m"], d + 1.0,
                        zc["los_step_m"], np.array([tr.x]), np.array([tr.z]), zc["cell_m"])[0])
    # 가까운 엄폐: 엔진 상한이 NONE이고 장애물 칸이 아닌 칸까지 거리
    safe = (grid.upper == 0) & ~grid.occupied
    if safe.any():
        X, Z = grid.centers()
        cover = float(np.min(np.hypot(X[safe] - own.x, Z[safe] - own.z)))
    else:
        cover = fp["cover_cap_m"]
    cover = min(cover, fp["cover_cap_m"])
    sp = tr.speed or 0.0
    hd = tr.heading_deg if tr.heading_deg is not None else 0.0
    closing_speed = sp * math.cos(math.radians(hd - b_e2o))
    t_en = enemy_aim_t if up >= 1 else fp["no_los_time_s"]
    t_us = own_fire_t if (los and reach) else fp["no_los_time_s"]
    return {"dist_m": d, "enemy_off_deg": off, "enemy_closing_deg_s": closing, "enemy_aim_time_s": enemy_aim_t,
            "own_yaw_rem_deg": yaw_rem, "own_pitch_rem_deg": pitch_rem, "own_reload_rem_s": own_reload_rem_s,
            "own_fire_time_s": own_fire_t, "eng_upper": float(up), "eng_lower": float(lw), "own_los": float(los),
            "own_reach": float(reach), "cover_dist_m": cover, "enemy_speed": sp,
            "enemy_closing_speed": closing_speed, "time_margin_s": t_en - t_us}


def baseline(f: dict, params: dict) -> str:
    """첫 발 시간 비교 기준 모델. 아군이 볼 수 있고 맞힐 수 있으며, margin만큼 먼저 쏠 수 있으면 ADV."""
    m = params["baseline"]["margin_s"]
    return ADV if (f["own_los"] and f["own_reach"] and f["time_margin_s"] > m) else DISADV


def score(f: dict, params: dict) -> Optional[float]:
    w = params["weights"]
    if w is None or params["norm"] is None:
        return None
    mu, sd = params["norm"]["mean"], params["norm"]["std"]
    s = params["bias"]
    for k in FEATURES:
        s += w[k] * (f[k] - mu[k]) / (sd[k] if sd[k] > 0 else 1.0)
    return float(s)


def judge(frame, grid, ter, cfg: dict, params: dict, prev_muzzle_az=None, prev_dt=None,
          own_reload_rem_s=None) -> AdvResult:
    """적 1대 기준 판단 (여러 대는 v0.1 범위 밖 → 첫 트랙만, 사유에 표시)."""
    reasons = []
    own = frame.own
    if own is None or own.x is None or own.turret_az_deg is None or own.gun_pitch_deg is None \
            or frame.quality.own_pose != Q.OK:
        return AdvResult(J_HOLD, reasons=["아군 자세 불량 또는 없음"])
    if frame.terrain is None or frame.turret is None or grid is None:
        return AdvResult(J_HOLD, reasons=["지형 또는 포탑 사양 없음"])
    if not frame.tracks:
        return AdvResult(J_NOT_COMPARABLE, reasons=["적 트랙 없음"])
    tr = frame.tracks[0]
    if len(frame.tracks) > 1:
        reasons.append(f"적 {len(frame.tracks)}대 중 첫 트랙만 판단 (v0.1)")
    if tr.quality in BAD_TRACK_Q or tr.x is None or tr.muzzle_az_deg is None:
        return AdvResult(J_HOLD, reasons=reasons + [f"적 트랙 품질 {tr.quality} 또는 위치·포구 방위 없음"])
    d = math.hypot(tr.x - own.x, tr.z - own.z)
    if classify_scenario(d) != NEAR:
        return AdvResult(J_NOT_COMPARABLE, reasons=reasons + [f"근거리 아님 (거리 {d:.1f} m, 시나리오 구분 기준)"])
    f = features(frame, grid, ter, cfg, params, prev_muzzle_az, prev_dt, own_reload_rem_s)
    base = baseline(f, params)
    s = score(f, params)
    if s is None:
        return AdvResult(J_NOT_CONFIGURED, None, base, f, reasons + ["가중치 미정 (config/near_adv.json weights null)"])
    band = params.get("even_band", 0.0) or 0.0
    thr = params.get("adv_threshold", 0.0) or 0.0      # 위험 허용 수준 (사용자 결정 2026-12-17: 위험 오판 5% → 1.0)
    st = EVEN if abs(s - thr) < band else (ADV if s > thr else DISADV)
    reasons.append(f"아군 첫 발 {f['own_fire_time_s']:.1f} s, 적 조준 {f['enemy_aim_time_s']:.1f} s, 점수 {s:+.2f}")
    return AdvResult(st, s, base, f, reasons)
