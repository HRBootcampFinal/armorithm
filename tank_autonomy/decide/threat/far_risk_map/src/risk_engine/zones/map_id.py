"""D-2 (v0.5.0): 받은 /update_obstacle 상자로 어느 맵인지 알아내고, 맵별 장애물 보정값을 고른다.

맵 식별 규칙
  - 설정 zones.obstacle_offset_by_map.maps의 각 맵 파일(sha256 확인)의 장애물 위치(x, z)와 상자 중심을 대조한다.
  - 개수가 같고, 모든 상자 중심에서 가장 가까운 맵 장애물까지 거리, 모든 맵 장애물에서 가장 가까운 상자 중심까지 거리가
    match_tol_m 이하이면 그 맵으로 본다. 둘 이상이 맞으면 식별하지 않는다.
  - 근거: shortdist 55개 상자 중심과 맵 위치 차이 최대 0.095 m (G-1 감사, verification/g1_los/results/g1_audit_v1.json)
  - 식별하지 못하면 zones.obstacle_offset_x_m(기본값)을 쓰고 이유를 남긴다. 추측해서 맵을 정하지 않는다.
  - 맵 항목에 box_reference(파일, sha256)가 있으면 맵 파일 위치 대신 그 실측 상자 중심과 대조한다 (v0.7.2 shortdist2:
    House001 상자 중심이 맵 위치에서 3.6 m 떨어짐). 맵 파일 sha256 확인은 그대로 한다.
  - 식별했지만 그 맵의 offset_x_m이 null(미정, v0.7.1 shortdist2)이면 기본값을 쓰고 이유를 남긴다.
"""
from __future__ import annotations

import hashlib
import json

import numpy as np

from ..config import project_path

_CACHE: dict = {}


def _map_points(path: str, sha256: str):
    key = (path, sha256)
    if key not in _CACHE:
        with open(project_path(path), "rb") as f:
            raw = f.read()
        got = hashlib.sha256(raw).hexdigest()
        if got != sha256:
            _CACHE[key] = (None, f"맵 파일 {path} sha256 불일치 (설정 {sha256[:12]}…, 파일 {got[:12]}…)")
        else:
            obs = json.loads(raw.decode("utf-8"))["obstacles"]
            _CACHE[key] = (np.array([[o["position"]["x"], o["position"]["z"]] for o in obs], float), None)
    return _CACHE[key]


def _ref_points(path: str, sha256: str):
    """실측 상자 기준 파일 → 상자 중심. 형식은 /update_obstacle 본문의 obstacles와 같다."""
    key = ("ref", path, sha256)
    if key not in _CACHE:
        with open(project_path(path), "rb") as f:
            raw = f.read()
        got = hashlib.sha256(raw).hexdigest()
        if got != sha256:
            _CACHE[key] = (None, f"상자 기준 파일 {path} sha256 불일치 (설정 {sha256[:12]}…, 파일 {got[:12]}…)")
        else:
            obs = json.loads(raw.decode("utf-8"))["obstacles"]
            _CACHE[key] = (np.array([[(o["x_min"] + o["x_max"]) / 2, (o["z_min"] + o["z_max"]) / 2] for o in obs], float), None)
    return _CACHE[key]


def identify(boxes, by_map: dict) -> tuple:
    """반환: (map_id 또는 None, 설명 문자열)."""
    if not boxes:
        return None, "장애물 상자 없음"
    c = np.array([[(b[0] + b[1]) / 2, (b[2] + b[3]) / 2] for b in boxes], float)
    tol = float(by_map["match_tol_m"])
    hits, notes = [], []
    for mid, m in by_map["maps"].items():
        pts, err = _map_points(m["file"], m["sha256"])
        ref = m.get("box_reference")
        if not err and ref:
            pts, err = _ref_points(ref["file"], ref["sha256"])
        if err:
            notes.append(err)
            continue
        if len(pts) != len(c):
            notes.append(f"{mid}: 개수 {len(pts)} ≠ 상자 {len(c)}")
            continue
        d = np.hypot(c[:, None, 0] - pts[None, :, 0], c[:, None, 1] - pts[None, :, 1])
        worst = max(float(d.min(axis=1).max()), float(d.min(axis=0).max()))
        if worst <= tol:
            hits.append((mid, worst))
        else:
            notes.append(f"{mid}: 최대 위치 차 {worst:.2f} m > {tol} m")
    if len(hits) == 1:
        return hits[0][0], f"{hits[0][0]} (상자 {len(c)}개, 최대 위치 차 {hits[0][1]:.3f} m)"
    if len(hits) > 1:
        return None, "둘 이상의 맵과 맞음: " + ", ".join(h[0] for h in hits)
    return None, "; ".join(notes) or "맞는 맵 없음"


def resolve_offset(grid, zones: dict) -> tuple:
    """grid(TerrainGrid)에 쓸 보정값. 반환: (offset_m, map_id 또는 None, 근거 문자열).

    zones.obstacle_offset_by_map이 없으면(v0.4.0 설정) 맵 식별 없이 zones.obstacle_offset_x_m을 쓴다.
    """
    default = zones["obstacle_offset_x_m"]
    by_map = zones.get("obstacle_offset_by_map")
    if not by_map:
        return default, None, "단일 보정값 (맵별 설정 없음)"
    mid, why = identify(getattr(grid, "boxes", None), by_map)
    if mid is None:
        return default, None, f"맵 미식별 → 기본값 {default} m ({why})"
    off = by_map["maps"][mid]["offset_x_m"]
    if off is None:                     # v0.7.1: 맵은 식별했지만 보정값 미정(실측 전) → 기본값, 이유를 남긴다
        return default, mid, f"맵 {why}, 보정값 미정(실측 전) → 기본값 {default} m"
    return off, mid, f"맵 {why} → {off} m"
