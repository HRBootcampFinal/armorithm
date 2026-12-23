"""위험도 지도 설정 읽기. 경로는 프로젝트 루트 기준 상대 경로를 허용한다."""
from __future__ import annotations

import json
import os

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_PATH = os.path.join(ROOT, "config", "risk_map_v0.1.json")


def resolve(path: str) -> str:
    return path if os.path.isabs(path) else os.path.join(ROOT, path)


def load(path: str = DEFAULT_PATH) -> dict:
    with open(resolve(path), encoding="utf-8") as f:
        cfg = json.load(f)
    for key in ("engine_config", "grid", "map", "anchors", "zone_score", "hit", "e18", "temporal", "output"):
        if key not in cfg:
            raise ValueError(f"risk_map 설정에 '{key}' 없음: {path}")
    if cfg["grid"]["cell_m"] != 1.0:
        raise ValueError("MVP는 1 m 격자만 지원한다 (확정사항)")
    return cfg
