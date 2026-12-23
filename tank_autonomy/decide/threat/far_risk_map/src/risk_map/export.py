"""경로팀 전달 메시지 (규격 c104.risk_map/1, C1.04 제안 초안 v0.1).

좌표: risk[iz][ix], ix = floor((x − origin_x)/cell_m), iz = floor((z − origin_z)/cell_m) (엔진 ThreatGrid.ij와 같음).
risk는 확률이 아니다. occupied(장애물)는 통행 불가 표시이며 risk와 별개다. valid_until이 지난 지도는 쓰지 않는다.
"""
from __future__ import annotations

import base64
import json

import numpy as np

SCHEMA = "c104.risk_map/1"


def _b64(a: bytes) -> str:
    return base64.b64encode(a).decode("ascii")


def encode(res, rm_cfg: dict, map_sha256: str) -> dict:
    nz, nx = res.risk.shape
    q = np.clip(np.rint(np.asarray(res.risk, float) * 255.0), 0, 255).astype(np.uint8)
    return {
        "schema": SCHEMA, "seq": res.seq, "episode_id": res.episode_id,
        "t": round(float(res.t), 3), "valid_until": round(float(res.t) + float(rm_cfg["output"]["valid_s"]), 3),
        "status": res.status, "degraded": list(res.degraded),
        "map": {"name": rm_cfg["map"]["name"], "sha256": map_sha256, "origin_xz": [0.0, 0.0], "cell_m": 1.0,
                "nx": nx, "nz": nz, "index": "risk[iz][ix], ix = floor((x - origin_x)/cell_m), iz = floor((z - origin_z)/cell_m)"},
        "risk": {"dtype": "uint8", "scale": 255, "encoding": "base64", "order": "row_major_z_then_x", "data": _b64(q.tobytes())},
        "masks": {"occupied": {"encoding": "bitpack_base64", "data": _b64(np.packbits(np.asarray(res.occupied, bool)).tobytes())},
                  "hold": {"encoding": "bitpack_base64", "data": _b64(np.packbits(np.asarray(res.hold, bool)).tobytes())}},
        "basis": res.basis,
        "notes": ["risk는 0~1 종합 위험도 점수이며 확률이 아니다", "경로 결정·비용 변환은 경로 선택팀 담당",
                  "hit_model.calibration != CALIBRATED 이면 명중 가능성은 상대 점수"],
    }


def decode(msg: dict) -> dict:
    """경로팀 참고 구현: 메시지 → numpy 배열."""
    if msg.get("schema") != SCHEMA:
        raise ValueError(f"알 수 없는 schema: {msg.get('schema')}")
    nx, nz = msg["map"]["nx"], msg["map"]["nz"]
    n = nx * nz
    risk = np.frombuffer(base64.b64decode(msg["risk"]["data"]), np.uint8).reshape(nz, nx).astype(np.float32) / 255.0
    m = {k: np.unpackbits(np.frombuffer(base64.b64decode(v["data"]), np.uint8))[:n].astype(bool).reshape(nz, nx)
         for k, v in msg["masks"].items()}
    return {"risk": risk, **m}


def dumps(msg: dict) -> str:
    return json.dumps(msg, ensure_ascii=False, separators=(",", ":"), default=float)
