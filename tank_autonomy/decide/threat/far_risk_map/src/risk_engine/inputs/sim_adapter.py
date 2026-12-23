"""시뮬레이터 메시지 → 모델 입력. 아군 값만 꺼낸다 (GT 분리).

/info에는 적의 실제 값(enemy*)과 실제 거리(distance)가 들어 있다. 이 어댑터는 허용 목록(OWN_FIELDS)에 있는
필드만 읽고 나머지는 읽지 않는다. 버린 필드 이름은 감사 기록용으로 개수만 돌려준다.
"""
from __future__ import annotations

from typing import Optional

from ..quality import Q
from ._check import num, vec3
from .model import OwnState, ShotEvent

# A-12: 모델 입력으로 허용하는 /info 필드 (이 목록 밖은 읽지 않는다)
OWN_FIELDS = ("time", "playerPos", "playerSpeed", "playerHealth", "playerTurretX", "playerTurretY",
              "playerBodyX", "playerBodyY", "playerBodyZ")


def parse_info(body, bounds: dict) -> tuple[Optional[OwnState], Q, list, int]:
    """반환: (OwnState 또는 None, 품질, 문제 목록, 읽지 않은 필드 수)."""
    if not isinstance(body, dict):
        return None, Q.INVALID, ["본문이 JSON 객체가 아님"], 0
    ignored = sum(1 for k in body if k not in OWN_FIELDS)
    missing = [k for k in OWN_FIELDS if body.get(k) is None]
    if missing:
        return None, Q.MISSING, [f"필드 없음: {k}" for k in missing], ignored
    bad = [k for k in OWN_FIELDS if not (vec3(body[k]) if k == "playerPos" else num(body[k]))]
    if bad:
        return None, Q.INVALID, [f"형식 오류: {k}" for k in bad], ignored
    p = body["playerPos"]
    out = [a for a, v, lo, hi in (("x", p["x"], bounds["x_min"], bounds["x_max"]),
                                  ("z", p["z"], bounds["z_min"], bounds["z_max"])) if not lo <= v <= hi]
    yr = bounds.get("y_range")
    if yr is not None and not yr[0] <= p["y"] <= yr[1]:
        out.append("y")
    if out:
        return None, Q.INVALID, [f"범위 밖: playerPos.{a}" for a in out], ignored
    own = OwnState(t=float(body["time"]), x=float(p["x"]), y=float(p["y"]), z=float(p["z"]),
                   speed=float(body["playerSpeed"]), body_az_deg=float(body["playerBodyX"]),
                   body_pitch_deg=float(body["playerBodyY"]), body_roll_deg=float(body["playerBodyZ"]),
                   turret_az_deg=float(body["playerTurretX"]), gun_pitch_deg=float(body["playerTurretY"]),
                   health=float(body["playerHealth"]))
    return own, Q.OK, [], ignored


# 가용표 필드 → /info 키 (모드별 판독. 어느 필드를 /info에서 읽는지는 availability.py가 정한다)
INFO_KEYS = {"position": ("playerPos",), "speed": ("playerSpeed",), "turret_az": ("playerTurretX",),
             "gun_pitch": ("playerTurretY",), "body_az": ("playerBodyX",),
             "body_pitch_roll": ("playerBodyY", "playerBodyZ"), "health": ("playerHealth",)}


def parse_info_mode(body, bounds: dict, info_fields: tuple) -> tuple[Optional[dict], Q, dict, int]:
    """모드별 /info 판독. info_fields(가용표에서 source가 "info"인 필드)와 time만 읽는다.

    그 밖의 키는 값이 있어도 읽지 않는다 (Versus 모드의 멈춘 playerPos·100 고정 체력, GT enemy* 모두 해당).
    반환: (값 dict 또는 None, 품질, {필드: 품질} 문제, 읽지 않은 키 수).
      time이 없거나 틀리면 메시지 전체를 거부한다 (시각 없이 세션 규칙을 적용할 수 없음).
      읽어야 하는 필드가 없으면(Q_MISSING) 또는 틀리면(Q_INVALID) 메시지 전체를 거부한다 (기존 parse_info와 같은 기준).
    """
    if not isinstance(body, dict):
        return None, Q.INVALID, {"time": Q.INVALID}, 0
    keys = ("time",) + tuple(k for f in info_fields for k in INFO_KEYS[f])
    ignored = sum(1 for k in body if k not in keys)
    probs: dict = {}
    if body.get("time") is None:
        probs["time"] = Q.MISSING
    elif not num(body["time"]):
        probs["time"] = Q.INVALID
    for f in info_fields:
        for k in INFO_KEYS[f]:
            v = body.get(k)
            if v is None:
                probs[f] = Q.MISSING
            elif not (vec3(v) if k == "playerPos" else num(v)):
                probs.setdefault(f, Q.INVALID)
    if "position" in info_fields and "position" not in probs:
        p = body["playerPos"]
        bad = not (bounds["x_min"] <= p["x"] <= bounds["x_max"] and bounds["z_min"] <= p["z"] <= bounds["z_max"])
        yr = bounds.get("y_range")
        if bad or (yr is not None and not yr[0] <= p["y"] <= yr[1]):
            probs["position"] = Q.INVALID
    if probs:
        q = Q.MISSING if Q.MISSING in probs.values() else Q.INVALID
        return None, q, probs, ignored
    out = {"t": float(body["time"])}
    if "position" in info_fields:
        p = body["playerPos"]
        out["position"] = (float(p["x"]), float(p["y"]), float(p["z"]))
    for f in info_fields:
        if f != "position":
            out[f] = tuple(float(body[k]) for k in INFO_KEYS[f]) if f == "body_pitch_roll" else float(body[INFO_KEYS[f][0]])
    if "turret_az" in out:
        out["turret_az"] %= 360.0
    return out, Q.OK, {}, ignored


# A-15: /get_action 요청 본문에서 허용하는 키 (아군 것만). 그 밖의 키는 읽지 않는다
ACTION_FIELDS = ("position", "turret")


def parse_action(body, bounds: Optional[dict] = None) -> tuple[Optional[dict], Q, list]:
    """/get_action 요청 본문 → {position, turret_az, gun_pitch, ignored}. 시각 필드는 없다 (receiver가 /info 시각으로 짝지음).

    position·turret가 없으면 Q_MISSING (versus에서는 계약상 와야 하는 값), 형식 오류는 Q_INVALID.
    """
    if not isinstance(body, dict):
        return None, Q.INVALID, ["/get_action 본문이 객체가 아님"]
    pos, tur = body.get("position"), body.get("turret")
    missing = [k for k, v in (("position", pos), ("turret", tur)) if v is None]
    if missing:
        return None, Q.MISSING, [f"필드 없음: {k}" for k in missing]
    if not vec3(pos) or not (isinstance(tur, dict) and num(tur.get("x")) and num(tur.get("y"))):
        return None, Q.INVALID, ["/get_action position·turret 형식 오류"]
    if bounds is not None and not (bounds["x_min"] <= pos["x"] <= bounds["x_max"]
                                   and bounds["z_min"] <= pos["z"] <= bounds["z_max"]):
        return None, Q.INVALID, ["범위 밖: /get_action position"]
    return {"position": (float(pos["x"]), float(pos["y"]), float(pos["z"])),
            "turret_az": float(tur["x"]) % 360.0, "gun_pitch": float(tur["y"]),
            "ignored": sum(1 for k in body if k not in ACTION_FIELDS)}, Q.OK, []


def parse_bullet(body, t_recv: float) -> tuple[Optional[ShotEvent], list]:
    """/update_bullet (A-13)."""
    if not (isinstance(body, dict) and all(num(body.get(k)) for k in ("x", "y", "z"))
            and isinstance(body.get("hit"), str)):
        return None, ["/update_bullet 형식 오류"]
    return ShotEvent(t_recv, float(body["x"]), float(body["y"]), float(body["z"]), body["hit"]), []


def parse_obstacles(body) -> tuple[Optional[list], list]:
    """/update_obstacle → [(x_min, x_max, z_min, z_max), ...]. 지형 격자 로컬 대안(A-09)에 쓴다."""
    obs = body.get("obstacles") if isinstance(body, dict) else None
    if not isinstance(obs, list):
        return None, ["/update_obstacle 형식 오류"]
    boxes = []
    for o in obs:
        if not (isinstance(o, dict) and all(num(o.get(k)) for k in ("x_min", "x_max", "z_min", "z_max"))
                and o["x_min"] <= o["x_max"] and o["z_min"] <= o["z_max"]):
            return None, ["/update_obstacle 항목 형식 오류"]
        boxes.append((float(o["x_min"]), float(o["x_max"]), float(o["z_min"]), float(o["z_max"])))
    return boxes, []
