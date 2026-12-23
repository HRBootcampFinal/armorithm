"""인식팀 트랙 메시지 → EnemyTrack. 형식은 임의 가정이다 (A-01~A-07, ASSUMED_FORMATS.md).

가정 형식 perception.tracks/0-assumed
{
  "schema": "perception.tracks/0-assumed",
  "t_gen": 12.3,                       # 이 묶음의 생성 sim_time (s)
  "tracks": [{
    "track_id": "T1",
    "state": "OBSERVED",               # OBSERVED | PREDICTED | LOST
    "t_last_obs": 12.3, "t_first_det": 4.1,
    "position": {"x": 60.0, "z": 280.0}, "pos_cov": [1.0, 0.0, 1.0],
    "velocity": {"speed": 2.0, "heading_deg": 90.0},
    "muzzle_az_deg": 180.0, "muzzle_sigma_deg": 3.0,
    "body_az_deg": 180.0,
    "cls": "tank", "confidence": 0.92
  }]
}
실제 형식을 받으면 parse_tracks와 이 설명만 바꾸면 된다. 엔진은 EnemyTrack만 본다.
"""
from __future__ import annotations

from typing import Optional

from ..quality import Q
from ._check import num, opt_num, vec2
from .model import EnemyTrack

SCHEMA = "perception.tracks/0-assumed"
TRACK_STATES = {"OBSERVED": Q.OK, "PREDICTED": Q.PREDICTED, "LOST": Q.LOST}   # A-05


def _cov(v) -> tuple[Optional[tuple], Optional[str]]:      # A-02
    if v is None:
        return None, None
    if not (isinstance(v, list) and len(v) == 3 and all(num(x) for x in v)):
        return None, "pos_cov 형식 오류"
    sxx, sxz, szz = map(float, v)
    if sxx <= 0 or szz <= 0 or sxx * szz - sxz * sxz <= 0:
        return None, "pos_cov가 양의 정부호가 아님"
    return (sxx, sxz, szz), None


def _velocity(v) -> tuple[Optional[float], Optional[float], Optional[str]]:     # A-03
    if v is None:
        return None, None, None
    if not (isinstance(v, dict) and num(v.get("speed")) and opt_num(v.get("heading_deg"))):
        return None, None, "velocity 형식 오류"
    if v["speed"] < 0:
        return None, None, "speed 음수"
    h = v.get("heading_deg")
    return float(v["speed"]), (None if h is None else float(h) % 360.0), None


def _track(d: dict, t_gen: float, bounds: dict, min_conf) -> EnemyTrack:
    issues = []
    tid = d.get("track_id")
    if not (isinstance(tid, str) and tid):
        raise ValueError("track_id 없음")
    state = d.get("state")
    if state not in TRACK_STATES:
        return EnemyTrack(tid, t_gen, str(state), None, None, None, None, None, None, None, None, None, None, None,
                          None, Q.INVALID, ("state 값 오류",))
    q = TRACK_STATES[state]
    pos = d.get("position")
    x = z = None
    if pos is None:
        if state != "LOST":
            q = Q.MISSING
            issues.append("position 없음")
    elif not vec2(pos):
        q = Q.INVALID
        issues.append("position 형식 오류")
    else:
        x, z = float(pos["x"]), float(pos["z"])
        if not (bounds["x_min"] <= x <= bounds["x_max"] and bounds["z_min"] <= z <= bounds["z_max"]):
            q = Q.INVALID
            issues.append("position 범위 밖")
    cov, e = _cov(d.get("pos_cov"))
    if e:
        q = Q.INVALID
        issues.append(e)
    speed, heading, e = _velocity(d.get("velocity"))
    if e:
        q = Q.INVALID
        issues.append(e)
    for k in ("t_last_obs", "t_first_det", "muzzle_az_deg", "muzzle_sigma_deg", "body_az_deg", "confidence"):
        if not opt_num(d.get(k)):
            q = Q.INVALID
            issues.append(f"{k} 형식 오류")
    ms = d.get("muzzle_sigma_deg")
    if num(ms) and ms < 0:
        q = Q.INVALID
        issues.append("muzzle_sigma_deg 음수")
    conf = d.get("confidence")
    if num(conf) and not 0.0 <= conf <= 1.0:
        q = Q.INVALID
        issues.append("confidence 범위 밖")
    if q in (Q.OK, Q.PREDICTED) and min_conf is not None and num(conf) and conf < min_conf:
        q = Q.LOW_CONF
        issues.append(f"confidence {conf} < {min_conf}")
    f = lambda k: float(d[k]) if num(d.get(k)) else None   # noqa: E731
    maz, baz = f("muzzle_az_deg"), f("body_az_deg")
    # [v0.7.5] 선택 필드: gun_pitch_deg(도, 위 +), gun_pitch_frame("world"|"hull"). 형식 오류는 값만 버리고 사유를 남긴다
    gp, gf = d.get("gun_pitch_deg"), d.get("gun_pitch_frame")
    if gp is not None and not num(gp):
        issues.append("gun_pitch_deg 형식 오류 (버림)")
        gp = None
    if gf not in (None, "world", "hull"):
        issues.append(f"gun_pitch_frame 값 모름: {gf!r} (기준 미상으로 처리)")
        gf = None
    if gp is not None and gf is None:
        issues.append("gun_pitch_deg 기준(world/hull) 미상")
    vis = d.get("visibility")
    if vis is not None:
        issues.append(f"visibility={vis}" + (f" ({d.get('visibility_reason')})" if d.get("visibility_reason") else ""))
    return EnemyTrack(tid, t_gen, state, f("t_last_obs"), f("t_first_det"), x, z, cov, speed, heading,
                      None if maz is None else maz % 360.0, f("muzzle_sigma_deg"),
                      None if baz is None else baz % 360.0, d.get("cls") if isinstance(d.get("cls"), str) else None,
                      f("confidence"), q, tuple(issues), None if gp is None else float(gp), gf)


def parse_tracks(body, bounds: dict, min_conf=None) -> tuple[Optional[float], list, list]:
    """반환: (t_gen 또는 None, [EnemyTrack], 메시지 수준 문제 목록). 예외를 내지 않는다."""
    if not isinstance(body, dict) or not num(body.get("t_gen")) or not isinstance(body.get("tracks"), list):
        return None, [], ["트랙 메시지 형식 오류 (t_gen·tracks)"]
    issues = []
    if body.get("schema") != SCHEMA:
        issues.append(f"schema가 {SCHEMA}가 아님: {body.get('schema')!r} (가정 형식으로 해석 시도)")
    t_gen = float(body["t_gen"])
    out, seen = [], set()
    for i, d in enumerate(body["tracks"]):
        if not isinstance(d, dict):
            issues.append(f"tracks[{i}] 객체 아님")
            continue
        try:
            tr = _track(d, t_gen, bounds, min_conf)
        except ValueError as e:
            issues.append(f"tracks[{i}] {e}")
            continue
        if tr.track_id in seen:
            issues.append(f"track_id 중복: {tr.track_id} (둘 다 유지)")
        seen.add(tr.track_id)
        out.append(tr)
    return t_gen, out, issues
