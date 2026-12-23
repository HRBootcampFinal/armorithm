"""경로팀용: 위험도 지도 한 장을 받아 numpy 배열로 바꾸는 예제 (numpy만 필요, 다른 폴더로 옮겨 써도 됨).

  python read_risk_map.py                       저장된 예시(sample_risk_map.json)
  python read_risk_map.py http://127.0.0.1:5050/risk_map    실행 중인 연동 프로그램
"""
import base64
import json
import os
import sys
import urllib.request

import numpy as np


def decode(msg: dict) -> dict:
    """반환: risk 0~1 (300, 300), occupied 장애물 칸, hold 판정 보류 칸. 읽는 순서는 배열[int(z), int(x)]."""
    if msg["schema"] != "c104.risk_map/1":
        raise ValueError(f"모르는 형식: {msg['schema']}")
    nx, nz = msg["map"]["nx"], msg["map"]["nz"]
    bits = lambda k: np.unpackbits(np.frombuffer(base64.b64decode(msg["masks"][k]["data"]), np.uint8))[:nx * nz].astype(bool).reshape(nz, nx)  # noqa: E731,E501
    risk = np.frombuffer(base64.b64decode(msg["risk"]["data"]), np.uint8).reshape(nz, nx).astype(np.float32) / 255.0
    return {"risk": risk, "occupied": bits("occupied"), "hold": bits("hold")}


def load(src: str) -> dict:
    if src.startswith("http"):
        with urllib.request.urlopen(src, timeout=3) as r:      # 아직 지도가 없으면 503
            return json.load(r)
    with open(src, encoding="utf-8") as f:
        return json.load(f)


if __name__ == "__main__":
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sample_risk_map.json")
    m = load(sys.argv[1] if len(sys.argv) > 1 else here)
    g = decode(m)
    print("상태", m["status"], "| 시각", m["t"], "| 유효", m["valid_until"], "| 격자", g["risk"].shape)
    ox, oz = m["basis"]["own_xz"]
    print(f"아군 칸 ({ox:.1f}, {oz:.1f}) 위험도 {g['risk'][int(oz), int(ox)]:.2f}")
    print("위험도 0.5 초과", int((g["risk"] > 0.5).sum()), "칸 | 장애물", int(g["occupied"].sum()), "칸 | 판정 보류", int(g["hold"].sum()), "칸")
