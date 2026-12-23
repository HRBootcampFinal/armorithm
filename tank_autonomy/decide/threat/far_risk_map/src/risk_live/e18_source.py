"""실제 E18: 예측팀 EnemyTracker(파티클 필터)를 원본 그대로 불러 쓴다. (2026-12-22 사용자 요청으로 연결)

원본(attachments/predictor_model)은 읽기만 하고, 인계 시점 해시(attachments_manifest.json)와 같을 때만 불러온다.
E18 메시지는 EnemyTracker.e18() 출력 그대로이고, 요청 형식인 points[].cells만 이 어댑터가 덧붙인다.
  cells = 같은 추적기 파티클을 predict()로 굴린 칸별 개수. e18()과 난수가 같아 평균이 일치해야 하며, 다르면 붙이지 않는다
  (그 경우 지도 쪽이 cov로 근사).
"""
from __future__ import annotations

import hashlib
import importlib
import json
import os
import sys

from risk_map.config import ROOT
from risk_map.e18 import cells_from_particles

REL = "attachments/predictor_model/predictor_model"
FILES = ("area.py", "particle_predictor.py", "enemy_track.py")
_CLS = None


def tracker_class():
    global _CLS
    if _CLS is not None:
        return _CLS
    with open(os.path.join(ROOT, "verification", "handover", "attachments_manifest.json"), encoding="utf-8") as f:
        want = {it["path"]: it["sha256"] for it in json.load(f)["files"]}
    for n in FILES:
        with open(os.path.join(ROOT, REL, n), "rb") as f:
            if hashlib.sha256(f.read()).hexdigest() != want.get(f"{REL}/{n}"):
                raise RuntimeError(f"예측팀 원본이 인계본과 다름: {REL}/{n}")
    names = [n[:-3] for n in FILES]
    saved = {n: sys.modules.pop(n) for n in names if n in sys.modules}
    path, nobyte = os.path.join(ROOT, REL), sys.dont_write_bytecode
    sys.path.insert(0, path)
    sys.dont_write_bytecode = True             # 원본 폴더에 __pycache__를 만들지 않는다
    try:
        _CLS = importlib.import_module("enemy_track").EnemyTracker
    finally:
        sys.path.remove(path)
        sys.dont_write_bytecode = nobyte
        for n in names:                        # area 같은 흔한 이름이 다른 코드와 섞이지 않게 뺀다
            sys.modules.pop(n, None)
        sys.modules.update(saved)
    return _CLS


class E18Source:
    def __init__(self, cell_m: float = 2.0):
        self.trk = tracker_class()(model="particle")
        self.cell_m = cell_m

    @property
    def episode_id(self) -> str:
        return self.trk.episode_id

    def new_episode(self) -> None:
        self.trk.new_episode()

    def observe(self, track: dict, t: float) -> dict:
        """가상 인식 OBSERVED 트랙 하나 → 추적기 입력 (명세 3장). 반환 {"accepted", "reason"}."""
        v = track.get("velocity") or {}
        return self.trk.observe(t, track["position"]["x"], track["position"]["z"], heading=track.get("body_az_deg"),
                                heading_sigma=None if track.get("body_az_deg") is None else track.get("body_sigma_deg"),
                                sigma_pos=float(max(track["pos_cov"][0], track["pos_cov"][2]) ** 0.5),
                                speed=v.get("speed"), confidence=track.get("confidence"))

    def message(self, t: float) -> dict:
        msg = self.trk.e18(t)
        pts = msg.get("points")
        if pts:
            age = max(0.0, float(t) - self.trk.last["t"])
            hs = [age + p["dt"] for p in pts]
            pred = self.trk.m.predict(([age] if age > 0 else []) + hs)[-len(hs):]
            if all(abs(a["x"] - p["x"]) < 2e-3 and abs(a["z"] - p["z"]) < 2e-3 for a, p in zip(pred, pts)):
                for h, a, p in zip(hs, pred, pts):
                    p["cells"] = cells_from_particles(a["samples"], self.cell_m, self.trk._s2(h) ** 0.5)
        return msg
