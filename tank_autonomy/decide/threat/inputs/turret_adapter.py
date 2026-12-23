"""O07 포탑 회전 속도·고저각 한계. 인터페이스 형식은 임의 가정 (A-10), 받기 전에는 설정의 로컬 값 (A-11).

가정 형식 turret.spec/0-assumed
{ "schema": "turret.spec/0-assumed", "yaw_rate_deg_s_per_weight": 40.0, "pitch_rate_deg_s": 5.3,
  "pitch_min_deg": -5.0, "pitch_max_deg": 10.0 }
"""
from __future__ import annotations

from typing import Optional

from ._check import num
from .model import TurretSpec

SCHEMA = "turret.spec/0-assumed"
KEYS = ("yaw_rate_deg_s_per_weight", "pitch_rate_deg_s", "pitch_min_deg", "pitch_max_deg")


def _build(d: dict, source: str) -> tuple[Optional[TurretSpec], list]:
    if not isinstance(d, dict) or not all(num(d.get(k)) for k in KEYS):
        return None, ["포탑 사양 형식 오류"]
    if d["yaw_rate_deg_s_per_weight"] <= 0 or d["pitch_rate_deg_s"] <= 0 or d["pitch_min_deg"] >= d["pitch_max_deg"]:
        return None, ["포탑 사양 값 오류 (속도 ≤ 0 또는 하한 ≥ 상한)"]
    return TurretSpec(*(float(d[k]) for k in KEYS), source=source), []


def parse_spec(body) -> tuple[Optional[TurretSpec], list]:
    spec, issues = _build(body, "interface")
    if spec and body.get("schema") != SCHEMA:
        issues.append(f"schema가 {SCHEMA}가 아님")
    return spec, issues


def spec_from_config(cfg: dict) -> tuple[Optional[TurretSpec], list]:
    return _build(cfg["turret_local"], "local")
