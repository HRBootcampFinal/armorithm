"""Adapter connecting enemy_scenarios.py / live_csv.py with zone.py / watch.py.

Pure Python standard library + local zone module. No extra HTTP server spawned.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

import zone


def _finite(val: Any) -> Optional[float]:
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError, OverflowError):
        return None


def load_zone_pools(output_dir: str | Path) -> Dict[str, list]:
    """Load precomputed near/mid JSON rows from zone.py output directory."""
    out = Path(output_dir)
    pools: Dict[str, list] = {}
    for band_name in ("near", "mid"):
        p = out / f"{band_name}.json"
        if p.is_file():
            try:
                rows = json.loads(p.read_text(encoding="utf-8"))
                pools[band_name] = zone.model(rows if isinstance(rows, list) else [])
            except (OSError, ValueError, TypeError, KeyError):
                pools[band_name] = []
        else:
            pools[band_name] = []
    return pools


def to_pose5(
    xyz: Optional[Tuple[Optional[float], Optional[float], Optional[float]]],
    turret_az: Any = None,
    turret_elev: Any = None,
) -> Optional[List[float]]:
    """Build [x, y, z] or [x, y, z, turretX, turretY] expected by zone.predict()."""
    if not xyz or len(xyz) < 3:
        return None
    x, y, z = _finite(xyz[0]), _finite(xyz[1]), _finite(xyz[2])
    if x is None or z is None:
        return None
    if y is None:
        y = 0.0
    pose = [x, y, z]
    az = _finite(turret_az)
    if az is not None:
        el = _finite(turret_elev)
        pose.extend([az, el if el is not None else 0.0])
    return pose


def compute_distances(
    own_xyz: Optional[Tuple[Optional[float], Optional[float], Optional[float]]],
    enemy_xyz: Optional[Tuple[Optional[float], Optional[float], Optional[float]]],
) -> Tuple[Optional[float], Optional[float]]:
    if not own_xyz or not enemy_xyz:
        return None, None
    ox, oy, oz = _finite(own_xyz[0]), _finite(own_xyz[1]), _finite(own_xyz[2])
    ex, ey, ez = _finite(enemy_xyz[0]), _finite(enemy_xyz[1]), _finite(enemy_xyz[2])
    if None in (ox, oz, ex, ez):
        return None, None
    d_xz = math.hypot(ex - ox, ez - oz)
    if None not in (oy, ey):
        d_3d = math.dist((ox, oy, oz), (ex, ey, ez))
    else:
        d_3d = d_xz
    return round(d_xz, 4), round(d_3d, 4)


def predict_from_poses(
    pools: Dict[str, list],
    own_pose: Optional[List[float]],
    enemy_pose: Optional[List[float]],
    exclude_run: Optional[str] = None,
    include_red: bool = True,
    position_meta: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Predict blue/red impact distributions from normalized pose lists."""
    meta = dict(position_meta or {})
    if not own_pose or not enemy_pose:
        return {
            "zone_band": None,
            "dist_xz": None,
            "dist_3d": None,
            "blue": {"reason": "MISSING_POSE"},
            "red": {"reason": "MISSING_POSE"},
            "meta": meta,
        }

    d_xz = round(math.hypot(enemy_pose[0] - own_pose[0], enemy_pose[2] - own_pose[2]), 4)
    d_3d = round(math.dist(own_pose[:3], enemy_pose[:3]), 4)
    z_band = zone.band(d_3d)
    if not z_band:
        return {
            "zone_band": "far_or_out",
            "dist_xz": d_xz,
            "dist_3d": d_3d,
            "blue": {"reason": "OUT_OF_ZONE_RANGE"},
            "red": {"reason": "OUT_OF_ZONE_RANGE"},
            "meta": meta,
        }

    pool = pools.get(z_band) or []
    blue = zone.predict(pool, own_pose, enemy_pose, exclude=exclude_run)
    if include_red:
        red = (
            zone.predict(pool, enemy_pose, own_pose, exclude=exclude_run)
            if len(enemy_pose) >= 5
            else {"reason": "NO_RED_TURRET"}
        )
    else:
        red = {"reason": "RED_DISABLED"}

    return {
        "zone_band": z_band,
        "dist_xz": d_xz,
        "dist_3d": d_3d,
        "blue": blue,
        "red": red,
        "meta": meta,
    }


def predict_from_state(
    pools: Dict[str, list],
    state: Any,
    exclude_run: Optional[str] = None,
    include_red: bool = True,
    enemy_world_turret: Optional[float] = None,
) -> Dict[str, Any]:
    """Read enemy_scenarios.State safely (caller should hold state.lock)."""
    own_xyz, enemy_xyz, meta = state.positions.snapshot()
    if None in (own_xyz[0], own_xyz[2], enemy_xyz[0], enemy_xyz[2]):
        return {
            "zone_band": None,
            "dist_xz": None,
            "dist_3d": None,
            "blue": {"reason": "MISSING_XY"},
            "red": {"reason": "MISSING_XY"},
            "meta": meta,
        }

    a = to_pose5(own_xyz, getattr(state, "player_turret_az", None), getattr(state, "player_turret_elev", None))
    red_az = enemy_world_turret if enemy_world_turret is not None else getattr(state, "enemy_turret_raw", None)
    b = to_pose5(enemy_xyz, red_az, getattr(state, "enemy_body_pitch", None))
    return predict_from_poses(
        pools=pools,
        own_pose=a,
        enemy_pose=b,
        exclude_run=exclude_run,
        include_red=include_red,
        position_meta=meta,
    )


def summarize_prediction(pred: Dict[str, Any]) -> Dict[str, Any]:
    """Compact JSON-safe summary suitable for CSV/JSONL logging."""
    blue = pred.get("blue") or {}
    red = pred.get("red") or {}
    b_center = blue.get("center") or [None, None]
    r_center = red.get("center") or [None, None]
    return {
        "zone_band": pred.get("zone_band"),
        "dist_xz": pred.get("dist_xz"),
        "dist_3d": pred.get("dist_3d"),
        "blue_x": b_center[0],
        "blue_z": b_center[1],
        "blue_r80": blue.get("r80"),
        "blue_n": blue.get("n"),
        "blue_status": blue.get("reason", "ESTIMATE"),
        "red_x": r_center[0],
        "red_z": r_center[1],
        "red_r80": red.get("r80"),
        "red_n": red.get("n"),
        "red_status": red.get("reason", "ESTIMATE"),
    }


def append_jsonl(path: str | Path, record: Dict[str, Any]) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("a", encoding="utf-8") as f:
        f.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
