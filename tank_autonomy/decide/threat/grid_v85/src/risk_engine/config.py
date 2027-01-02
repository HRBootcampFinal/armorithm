"""엔진 설정 읽기. 파일을 못 읽으면 시작하지 않는다 (fail-closed, DD-09). 빠진 키를 기본값으로 채우지 않는다."""
from __future__ import annotations

import json
import os

SCHEMA = "c104.risk_engine.config/1"
PROJECT_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_PATH = os.path.join(PROJECT_ROOT, "config", "risk_engine_v8.5.json")
V050_PATH = os.path.join(PROJECT_ROOT, "config", "risk_engine.json")

REQUIRED = {
    "session": ("reset_confirm_n", "reset_time_max_s", "max_sim_ahead_s"),
    "freshness": ("own_stale_after_s", "track_stale_after_s"),
    "bounds": ("x_min", "x_max", "z_min", "z_max", "y_range"),
    "perception": ("min_confidence",),
    "input": ("mode", "action_stale_after_s", "speed_min_dt_s", "freeze"),
    "turret_local": ("yaw_rate_deg_s_per_weight", "pitch_rate_deg_s", "pitch_min_deg", "pitch_max_deg"),
    # D-5 (사용자 결정 2026-12-16): 키가 없으면 시작하지 않는다. null은 '미정'으로 허용하고
    # 그때는 기존대로 이동 여유 0을 쓰며 InputQuality.config_fallbacks에 기록한다.
    "own_vehicle": ("max_speed_fwd_m_s_per_weight",),
}


FREEZE_KEYS = ("info_pos_repeat_n", "cross_info_n", "pos_tol_m", "turret_tol_deg", "action_identical_max_s",
               "track_obs_repeat_n", "move_min_weight", "move_settle_s",
               "brake_decel_max_m_s2", "start_tol_m", "pitch_limit_margin_deg", "slope_window_m")


ZONES_KEYS = ("cell_m", "eye_height_m", "target_height_m", "los_step_m", "obstacle_offset_x_m",
              "l1_k_sigma", "base_dispersion_deg", "l2_horizon_s", "l2_max_weight", "muzzle_speed_m_s",
              "gravity_m_s2", "tilt_slope_radius_m", "tilt_plane_radius_m")
# null이면 그 판정을 하지 않는 키 (그 밖의 zones 키는 null이면 시작하지 않음)
ZONES_NULLABLE = ("base_dispersion_deg", "l1_k_sigma", "l2_horizon_s", "muzzle_speed_m_s", "gravity_m_s2")
class ConfigError(ValueError):
    pass


def load(path: str = DEFAULT_PATH) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            cfg = json.load(f)
    except (OSError, ValueError) as e:
        raise ConfigError(f"설정 파일을 읽을 수 없음: {path}: {e}") from None
    return validate(cfg)


def validate(cfg: dict) -> dict:
    if not isinstance(cfg, dict) or cfg.get("config_schema") != SCHEMA:
        raise ConfigError(f"config_schema가 {SCHEMA}가 아님")
    problems = []
    for sec, keys in REQUIRED.items():
        if not isinstance(cfg.get(sec), dict):
            problems.append(f"'{sec}' 절 없음")
            continue
        for k in keys:
            if k not in cfg[sec]:
                problems.append(f"'{sec}.{k}' 없음 (정해지지 않았으면 null로 둔다)")
    inp = cfg.get("input")
    if isinstance(inp, dict):
        if inp.get("mode") not in (None, "simulation", "versus"):
            problems.append(f"'input.mode'는 simulation | versus | null 중 하나 (받은 값: {inp.get('mode')!r})")
        fr = inp.get("freeze")
        for k in FREEZE_KEYS:
            if not isinstance(fr, dict) or k not in fr:
                problems.append(f"'input.freeze.{k}' 없음")
    tl = cfg.get("terrain_local")
    if isinstance(tl, dict) and "thin_box_fill" in tl and tl["thin_box_fill"] not in (None, "axis_min_one_cell"):
        # v0.7.7 선택 키. 없거나 null이면 v0.7.6 이하 격자 규칙
        problems.append(f"'terrain_local.thin_box_fill'은 null | axis_min_one_cell (받은 값: {tl['thin_box_fill']!r})")
    if "zones" in cfg:
        problems += zones_problems(cfg["zones"])
    if problems:
        raise ConfigError("; ".join(problems))
    return cfg


def zones_problems(z) -> list:
    """zones 절 검사. 절이 없으면 입력 계층만 쓰는 설정으로 보고 통과시키고, 위협 구역 계산에서 require_zones로 막는다."""
    if not isinstance(z, dict):
        return ["'zones' 절이 객체가 아님"]
    out = []
    for k in ZONES_KEYS:
        if k not in z:
            out.append(f"'zones.{k}' 없음 (정해지지 않았으면 null로 둔다)")
        elif z[k] is None and k not in ZONES_NULLABLE:
            out.append(f"'zones.{k}'는 null일 수 없음")
    # D-2 (v0.5.0): 맵별 장애물 보정. 선택 키. 있으면 구조를 검사한다 (없으면 v0.4.0처럼 단일 보정값)
    if "obstacle_offset_by_map" in z:
        bm = z["obstacle_offset_by_map"]
        if not isinstance(bm, dict) or not isinstance(bm.get("maps"), dict) or not bm["maps"]:
            out.append("'zones.obstacle_offset_by_map.maps'가 비었거나 객체가 아님")
        else:
            if not isinstance(bm.get("match_tol_m"), (int, float)) or bm["match_tol_m"] <= 0:
                out.append("'zones.obstacle_offset_by_map.match_tol_m'은 양수")
            for mid, m in bm["maps"].items():
                for k in ("file", "sha256", "offset_x_m"):
                    # offset_x_m은 키가 있어야 하고 null(미정)은 허용한다 (v0.7.1: 맵은 식별하되 보정값은 실측 전)
                    if not isinstance(m, dict) or k not in m or (k != "offset_x_m" and m[k] is None):
                        out.append(f"'zones.obstacle_offset_by_map.maps.{mid}.{k}' 없음")
                ref = m.get("box_reference") if isinstance(m, dict) else None
                if ref is not None and not (isinstance(ref, dict) and ref.get("file") and ref.get("sha256")):
                    out.append(f"'zones.obstacle_offset_by_map.maps.{mid}.box_reference'는 file·sha256 필요")
                if isinstance(m, dict) and m.get("offset_x_m") is not None and not isinstance(m["offset_x_m"], (int, float)):
                    out.append(f"'zones.obstacle_offset_by_map.maps.{mid}.offset_x_m'은 숫자 또는 null")
    # v8.5 선택 키. 없으면 v0.7.7 이하 동작
    if "l3_requires_hittable" in z and not isinstance(z["l3_requires_hittable"], bool):
        out.append("'zones.l3_requires_hittable'는 true | false")
    if "lost_track_policy" in z:
        lp = z["lost_track_policy"]
        if not isinstance(lp, dict):
            out.append("'zones.lost_track_policy'가 객체가 아님")
        else:
            ap = lp.get("applies_to")
            if not isinstance(ap, list) or not ap or not all(isinstance(q, str) and q.startswith("Q_") for q in ap):
                out.append("'zones.lost_track_policy.applies_to'는 Q_* 품질 코드 목록")
            for k in ("assume_aimed_at_own", "conservative_when_unknown"):
                if k not in lp or not isinstance(lp[k], bool):
                    out.append(f"'zones.lost_track_policy.{k}'는 true | false")
    # v0.7.7 가시선 경계 처리. 선택 키. 없으면 v0.7.6 이하 (격자 가시선만)
    if "obstacle_boundary" in z:
        ob = z["obstacle_boundary"]
        if not isinstance(ob, dict) or ob.get("method") != "box_segment_translation":
            out.append("'zones.obstacle_boundary.method'는 box_segment_translation")
        elif not isinstance(ob.get("margin_m"), (int, float)) or isinstance(ob.get("margin_m"), bool) or ob["margin_m"] <= 0:
            out.append("'zones.obstacle_boundary.margin_m'은 양수")
    return out


def require_zones(cfg: dict) -> None:
    if "zones" not in cfg:
        raise ConfigError("'zones' 절 없음: 위협 구역을 계산할 수 없음")
    p = zones_problems(cfg["zones"])
    if p:
        raise ConfigError("; ".join(p))


def project_path(rel: str) -> str:
    return rel if os.path.isabs(rel) else os.path.join(PROJECT_ROOT, rel)
