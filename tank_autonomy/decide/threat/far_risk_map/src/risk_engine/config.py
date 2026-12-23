"""엔진 설정 읽기. 파일을 못 읽으면 시작하지 않는다 (fail-closed, DD-09). 빠진 키를 기본값으로 채우지 않는다."""
from __future__ import annotations

import json
import os

SCHEMA = "c104.risk_engine.config/1"
PROJECT_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
# 기본 설정 (2026-12-18 v0.7.7 = v0.7.6 + 얇은 상자 격자 보완(terrain_local.thin_box_fill) + 가시선 경계 J_HOLD(zones.obstacle_boundary)
#   + L2 시간 1.5 s(사용자 결정). 격자·경계 방식은 구현 제안(시험값). 검증: verification/v077, docs/C1.04_위협구역_v0.7.7_구현및검증_v1.0.md.
#   되돌리기: 이 경로를 risk_engine_v0.7.6.json으로 (v0.7.6 동작 그대로 재현: 새 키가 없으면 옛 동작, 칸 단위 해시 대조 verification/v077/check_v076_reproduced.py).)
# 이전 (사용자 결정 2026-12-18 오후: v0.7.6 = v0.7.5 + M-10 경사 O2 잠정(평면 맞춤 3.5 m) + R-01 결함 수정(탄도 판정 미정 시 L1·L2 확정 안 함).
#   되돌리기: 이 경로를 risk_engine_v0.7.5.json으로 (v0.7.5 동작 그대로 재현: 새 키가 없으면 옛 동작).)
# 이전 (사용자 결정 2026-12-18: v0.7.5 = v0.7.4 + L3 사거리 원(최대 도달거리)·분리 출력. 되돌리기: 이 경로를 risk_engine_v0.7.4.json으로. 2026-12-17: v0.7.4 = v0.7.3 + 적 포탑 반지름 1.34 m(전달 자료). v0.7.3 = U-16 확정 0 + shortdist2 등록(보정 미정, 실측 상자로 식별) + 원거리 모래시계는 시야 접선 조건일 때만(포탑 반지름 미정 → 지금은 한 방향)). 이전 판은 파일로 보존:
#   config/risk_engine.json = v0.5.0, config/risk_engine_v0.6.0.json = v0.6.0, config/risk_engine_v0.7.0.json = v0.7.0, v0.7.1도 같은 이름 규칙
DEFAULT_PATH = os.path.join(PROJECT_ROOT, "config", "risk_engine_v0.7.7.json")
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


ZONES_KEYS = ("cell_m", "max_range_m", "eye_height_m", "target_height_m", "los_step_m", "obstacle_offset_x_m",
              "l1_k_sigma", "base_dispersion_deg", "l2_horizon_s", "l2_max_weight", "muzzle_speed_m_s",
              "gravity_m_s2", "tilt_slope_radius_m", "escape")
ESCAPE_KEYS = ("escape_time_limit_s", "safe_hold_s", "vmax_m_s_per_weight", "accel_m_s2_per_weight", "max_weight",
               "path_max_slope_deg", "route_step_m", "max_candidates")
# null이면 그 판정을 하지 않는 키 (그 밖의 zones 키는 null이면 시작하지 않음)
ZONES_NULLABLE = ("base_dispersion_deg", "l1_k_sigma", "l2_horizon_s", "muzzle_speed_m_s", "gravity_m_s2")
ESCAPE_NULLABLE = ("path_max_slope_deg",)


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
    e = z.get("escape")
    if isinstance(e, dict):
        for k in ESCAPE_KEYS:
            if k not in e:
                out.append(f"'zones.escape.{k}' 없음")
            elif e[k] is None and k not in ESCAPE_NULLABLE:
                out.append(f"'zones.escape.{k}'는 null일 수 없음")
    elif "escape" in z:
        out.append("'zones.escape'가 객체가 아님")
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
