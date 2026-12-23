"""엔진 호출 준비: v0.7.7 설정(메모리에서 1 m로), LONGDIST2 지형·장애물 격자, 프레임 생성.

엔진 원본 파일과 설정 파일은 읽기만 한다.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import sys
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .config import ROOT, resolve

sys.path.insert(0, os.path.join(ROOT, "src"))
from risk_engine import config as engine_config  # noqa: E402
from risk_engine.inputs import sim_adapter, terrain_adapter  # noqa: E402
from risk_engine.inputs.model import EnemyTrack, InputFrame, InputQuality, OwnState, TurretSpec  # noqa: E402
from risk_engine.quality import Q  # noqa: E402
from risk_engine.zones.threat import terrain_for_zones  # noqa: E402


def _sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_obstacle_boxes(capture_path: str) -> list:
    """시뮬레이터 기록(player.jsonl)의 마지막 비어 있지 않은 /update_obstacle → 엔진 상자 목록."""
    last = None
    with open(resolve(capture_path), encoding="utf-8") as f:
        for line in f:
            if '"/update_obstacle"' not in line:
                continue
            r = json.loads(line)
            body = r.get("body")
            if isinstance(body, dict) and body.get("obstacles"):
                last = body
    if last is None:
        raise ValueError(f"/update_obstacle 상자 없음: {capture_path}")
    boxes, issues = sim_adapter.parse_obstacles(last)
    if boxes is None:
        raise ValueError(f"상자 해석 실패: {issues}")
    return boxes


@dataclass
class EngineContext:
    cfg: dict                 # 엔진 설정 (zones.cell_m = 1.0으로 덮어쓴 사본)
    grid: object              # TerrainGrid (local, 상자 포함)
    turret: TurretSpec
    map_sha256: str
    boxes_sha256: str
    engine_cfg_sha256: str
    occupied: np.ndarray      # (nz, nx) bool, 엔진이 실제 쓰는 보정 후 장애물 칸
    heights: np.ndarray       # (nz, nx) m
    offset_m: float           # 적용된 장애물 보정
    nx: int
    nz: int
    cell_m: float

    def key(self) -> str:
        """앵커 캐시 키: 맵·상자·엔진 설정·격자가 같아야 같은 결과."""
        s = f"{self.map_sha256}|{self.boxes_sha256}|{self.engine_cfg_sha256}|cell{self.cell_m}"
        return hashlib.sha256(s.encode()).hexdigest()[:16]

    def track(self, x: float, z: float, muzzle_az: Optional[float], sigma: Optional[float], tid: str = "E",
              t: float = 0.0, quality: Q = Q.OK) -> EnemyTrack:
        return EnemyTrack(tid, t, "OBSERVED", t, t, float(x), float(z), None, 0.0, None,
                          muzzle_az, sigma, None, "tank", 0.9, quality)

    def own(self, x: Optional[float], z: Optional[float], t: float = 0.0) -> OwnState:
        return OwnState(t, x, None, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, None)

    def frame(self, tracks: list, own: Optional[OwnState] = None, t: float = 0.0) -> InputFrame:
        qual = InputQuality(own=Q.OK, own_pose=Q.OK, mode="simulation",
                            own_fields={"position": Q.OK, "turret_az": Q.OK, "gun_pitch": Q.OK},
                            tracks={tr.track_id: tr.quality for tr in tracks}, terrain=Q.OK, turret=Q.OK)
        return InputFrame(1, t, own if own is not None else self.own(None, None, t), list(tracks),
                          self.grid, self.turret, [], qual)


def build_context(rm_cfg: dict) -> EngineContext:
    eng_path = resolve(rm_cfg["engine_config"])
    cfg = copy.deepcopy(engine_config.load(eng_path))
    cfg["zones"]["cell_m"] = float(rm_cfg["grid"]["cell_m"])       # 메모리에서만 1 m
    tl = cfg["terrain_local"]
    hm = np.load(resolve(tl["heightmap"]))
    cap = rm_cfg["map"]["obstacle_capture"]
    boxes = load_obstacle_boxes(cap)
    grid = terrain_adapter.grid_from_local(hm, tl["heightmap_size_m"], tl["height_scale_m"], tl["cell_m"], boxes,
                                           thin_fill=tl.get("thin_box_fill"))
    tu = cfg["turret_local"]
    turret = TurretSpec(tu["yaw_rate_deg_s_per_weight"], tu["pitch_rate_deg_s"], tu["pitch_min_deg"],
                        tu["pitch_max_deg"], "local")
    ctx = EngineContext(cfg, grid, turret, _sha256(resolve(rm_cfg["map"]["file"])),
                        hashlib.sha256(json.dumps(boxes).encode()).hexdigest(), _sha256(eng_path),
                        None, np.asarray(grid.heights, float), 0.0, grid.nx, grid.nz, grid.cell_m)
    fr = ctx.frame([])
    ter, cells = terrain_for_zones(fr, cfg)
    ctx.occupied = np.asarray(ter.b, bool)
    ctx.offset_m = cells * grid.cell_m
    if grid.cell_m != rm_cfg["grid"]["cell_m"] or grid.nx != 300 or grid.nz != 300:
        raise ValueError(f"지형 격자가 1 m 300×300이 아님: cell {grid.cell_m}, {grid.nx}×{grid.nz}")
    return ctx
