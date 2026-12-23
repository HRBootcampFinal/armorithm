"""점수 식 (설계 v0.3 3·5절, v0.4 3.2절).

  Z  = 1 (L1) | S3 + (1 − S3)·exp(−t_turn/h) (L2, L3) | 0 (NONE)         h = 엔진 l2_horizon_s
  H  = p_floor + (1 − p_floor)·S_hit
  r  = Z·H
  R_F = Σ_k ω_k R_k,  ω_k ∝ exp(−dt_k/τ)
  R  = 1 − (1 − R0)(1 − λ·R_F)
"""
from __future__ import annotations

import numpy as np

from risk_engine.zones.threat import L1, L3  # noqa: E402


def zone_score(level: np.ndarray, turn_time_s: np.ndarray, s3: float, h: float) -> np.ndarray:
    level = np.asarray(level)
    mid = s3 + (1.0 - s3) * np.exp(-np.asarray(turn_time_s, float) / h)
    return np.where(level >= L1, 1.0, np.where(level >= L3, mid, 0.0)).astype(np.float32)


def hit_factor(s_hit: np.ndarray, p_floor: float) -> np.ndarray:
    return (p_floor + (1.0 - p_floor) * np.clip(s_hit, 0.0, 1.0)).astype(np.float32)


def time_weights(dts, tau: float) -> np.ndarray:
    dts = np.asarray(dts, float)
    if dts.size == 0:
        return dts
    w = np.exp(-dts / tau)
    return w / w.sum()


def integrate(r0: np.ndarray, rf: np.ndarray, lam: float) -> np.ndarray:
    return (1.0 - (1.0 - r0) * (1.0 - lam * rf)).astype(np.float32)
