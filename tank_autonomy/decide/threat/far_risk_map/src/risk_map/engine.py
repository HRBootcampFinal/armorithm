"""원거리 동적 위험도 지도 본체 (1:1, LONGDIST2, 1 m).

update(t, obs, e18, own_xz) → RiskMapResult
  obs   : 현재 관측 E01·E07 {t, x, z, muzzle_az, muzzle_sigma} 또는 None (이번 주기 관측 없음)
  e18   : E18 메시지 dict (C1.03 명세 + 선택 cells) 또는 None
  own_xz: 실제 아군 위치 (관측 시 모래시계, 미관측 시 가정 방향)

미관측 중에는 각 적 앵커에서 현재 아군을 향한다고 가정한다.
"""
from __future__ import annotations

import time
import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from . import e18 as E18
from .context import EngineContext, build_context
from .hit_model import HitLikelihoodModel, make_hit_model
from .score import hit_factor, integrate, time_weights, zone_score
from .zone_cache import AnchorCache


@dataclass
class RiskMapResult:
    t: float
    seq: int
    episode_id: Optional[str]
    status: str                         # OK | NO_KNOWN_THREAT | LOST_PRIOR | NO_INPUT
    risk: np.ndarray                    # (nz, nx) float32 0~1
    r0: np.ndarray
    rf: np.ndarray
    hold: np.ndarray                    # (nz, nx) bool, 현재 시점에서 하한 < 상한 (상한으로 계산한 칸)
    occupied: np.ndarray
    basis: dict
    degraded: list = field(default_factory=list)
    timing_ms: dict = field(default_factory=dict)
    slices: list = field(default_factory=list)     # [(dt, [(x, z, w), ...])] 시각화용 (앵커에 맞춘 표본)


class RiskMapEngine:
    def __init__(self, rm_cfg: dict, ctx: Optional[EngineContext] = None, hit_model: Optional[HitLikelihoodModel] = None):
        self.cfg = rm_cfg
        self.ctx = ctx or build_context(rm_cfg)
        self.cache = AnchorCache(self.ctx, rm_cfg)
        self.hit = hit_model or make_hit_model(rm_cfg, self.ctx.cfg)
        zc = self.ctx.cfg["zones"]
        self.h = float(zc["l2_horizon_s"])
        self.s3 = float(rm_cfg["zone_score"]["S3"])
        self.p_floor = float(rm_cfg["hit"]["p_floor"])
        self.tau = float(rm_cfg["temporal"]["tau_s"])
        self.lam = float(rm_cfg["temporal"]["lambda"])
        self.n = self.ctx.nx * self.ctx.nz
        self.shape = (self.ctx.nz, self.ctx.nx)
        self.seq = 0
        self.reset()

    def reset(self, episode_id=None):
        self.episode_id = episode_id
        self.muzzle = None          # (az, sigma, t)
        self.last_obs = None

    def note_obs(self, obs: dict, episode_id=None):
        """관측만 기억한다 (지도 계산 없이). 실시간 연동에서 계산 중에 지나간 관측을 놓치지 않으려고 쓴다."""
        if episode_id is not None and episode_id != self.episode_id:
            self.reset(episode_id)
        self.last_obs = dict(obs)
        if obs.get("muzzle_az") is not None:
            self.muzzle = (float(obs["muzzle_az"]), obs.get("muzzle_sigma"), float(obs["t"]))

    # ---------------------------------------------------------------- 부품
    def _blocked(self, x, z):
        return bool(self.ctx.occupied[int(z // self.ctx.cell_m), int(x // self.ctx.cell_m)])

    def _s_hit(self, ad):
        s = getattr(ad, "_s_hit", None)
        if s is None or getattr(ad, "_s_hit_id", None) is not self.hit:
            s = np.asarray(self.hit.score(ad.d, ad.dh), np.float32)
            if s.shape != ad.d.shape or not np.all(np.isfinite(s)) or s.min() < 0 or s.max() > 1:
                raise ValueError("명중 가능성 모델 출력 계약 위반 (모양·유한·0~1)")
            ad._s_hit, ad._s_hit_id = s, self.hit
        return s

    def _slice(self, samples, own_xz, want_hold=False, *, assumed=False, memo=None):
        """표본 [(x, z, w)] → (R_k 평면 배열, 보류 평면 배열 또는 None, 앵커 표본 목록, 모래시계 여부)."""
        if memo is None:
            memo = {}
        acc = np.zeros(self.n, np.float32)
        hold = np.zeros(self.n, bool) if want_hold else None
        merged = {}
        for x, z, w in samples:
            a = self.cache.snap(x, z)
            if a is None:
                continue
            merged[a] = merged.get(a, 0.0) + w
        tot = sum(merged.values())
        az, sig = (self.muzzle[0], self.muzzle[1]) if self.muzzle else (None, None)
        ox, oz = own_xz if own_xz is not None else (None, None)
        reps, bidir_any = [], False
        for (ia, ja), w in merged.items():
            w = w / tot
            ad = self.cache.get(ia, ja)
            key = (ia, ja)
            if key not in memo:
                direction = az
                if assumed:
                    direction = None
                    if ox is not None and oz is not None and (ox, oz) != (ad.x, ad.z):
                        direction = math.degrees(math.atan2(ox - ad.x, oz - ad.z)) % 360
                lo, hi, tt, bidir = self.cache.levels(ad, direction, sig, ox, oz, assumed=assumed)
                r = zone_score(hi, tt, self.s3, self.h) * hit_factor(self._s_hit(ad), self.p_floor)
                memo[key] = (r, bidir, ad.idx[lo < hi] if want_hold else None)
            r, bidir, uncertain = memo[key]
            bidir_any |= bidir
            acc[ad.idx] += w * r            # idx는 앵커 안에서 중복 없음
            if want_hold:
                hold[uncertain] = True
            reps.append((ad.x, ad.z, w))
        return np.clip(acc, 0.0, 1.0), hold, reps, bidir_any

    def _lost_map(self, own_xz):
        # No location posterior remains. Sample the same uniform prior deterministically.
        anchors = self.cache.all_anchors()
        count = min(len(anchors), max(1, int(self.cfg["e18"].get("lost_reps", 48))))
        if not count:
            raise ValueError("No valid LOST anchors")
        ids = ((np.arange(count) + 0.5) * len(anchors) / count).astype(int)
        samples = [(*self.cache.anchor_pos(*anchors[i]), 1.0 / count) for i in ids]
        return self._slice(samples, own_xz, want_hold=True, assumed=True)

    def update(self, t: float, obs: Optional[dict], e18: Optional[dict], own_xz=None, *, own_state=None) -> RiskMapResult:
        t0 = time.perf_counter()
        if own_state is not None:
            if own_xz is not None:
                raise ValueError("Supply only own_xz or own_state")
            own_xz = (own_state.x, own_state.z)
        if own_xz is not None:
            x, z = own_xz
            own_xz = ((float(x), float(z)) if x is not None and z is not None
                      and math.isfinite(x) and math.isfinite(z) and self.cache.in_map(x, z) else None)
        self.seq += 1
        ep = (e18 or {}).get("episode_id")
        if ep is not None and ep != self.episode_id:
            self.reset(ep)
        if obs is not None:
            self.note_obs(obs)
        ecfg = self.cfg["e18"]
        zeros = np.zeros(self.shape, np.float32)
        basis = {"engine_param_version": self.ctx.cfg.get("param_version"), "risk_map_version": "0.1",
                 "map": self.cfg["map"]["name"], "obstacle_offset_m": self.ctx.offset_m,
                 "own_xz": list(own_xz) if own_xz is not None else None,
                 "muzzle_az_deg": None if self.muzzle is None else round(self.muzzle[0], 2),
                 "muzzle_t": None if self.muzzle is None else self.muzzle[2],
                 "e18_t_gen": None if e18 is None else e18.get("t_gen"),
                 "hit_model": dict(self.hit.describe(), status="OK", calibration="UNCALIBRATED", p_floor=self.p_floor)}
        status = (e18 or {}).get("status", "NO_INPUT") if e18 is not None else ("OK" if self.last_obs else "NO_INPUT")
        occ = self.ctx.occupied
        # 관측이 E18 상태보다 우선한다: E18이 아직 NO_TRACK/LOST여도 관측한 적은 지도에 넣고, E18 예측만 뺀다
        degraded = []
        if (status == "NO_TRACK" and self.last_obs is not None) or (status == "LOST" and obs is not None):
            degraded.append(f"E18_{status}")
            e18, status = None, "OK"
        if status == "NO_TRACK" or (e18 is None and self.last_obs is None):
            return RiskMapResult(t, self.seq, self.episode_id, "NO_KNOWN_THREAT", zeros, zeros, zeros,
                                 np.zeros(self.shape, bool), occ, basis, timing_ms={"total": (time.perf_counter() - t0) * 1e3})
        assumed = status == "LOST" or not obs or obs.get("muzzle_az") is None
        basis["muzzle_mode"] = ("toward_own" if own_xz is not None else "unknown") if assumed else "observed"
        if assumed:
            basis["last_observed_az_deg"] = basis["muzzle_az_deg"]
            basis["muzzle_az_deg"] = None
        if status == "LOST" or (not obs and self.last_obs is not None and
                                t - self.last_obs["t"] > ecfg["k0_stale_s"] and
                                not (e18 or {}).get("points")):
            flat, held, reps, _ = self._lost_map(own_xz)
            pr = flat.reshape(self.shape)
            basis.update(k0_source="uniform_prior", prior_samples=len(reps))
            return RiskMapResult(t, self.seq, self.episode_id, "LOST_PRIOR", pr, pr, zeros, held.reshape(self.shape), occ,
                                 basis, degraded, slices=[(0.0, reps)], timing_ms={"total": (time.perf_counter() - t0) * 1e3})

        # 미래 시점 표본
        future, modes = [], set()
        for pt in (e18 or {}).get("points") or []:
            rem = float(e18["t_gen"]) + float(pt["dt"]) - t
            if rem <= 0:
                continue
            s, mode = E18.point_samples(pt, ecfg, self.cache.sp, self._blocked)
            modes.add(mode)
            if s:
                future.append((rem, s))
        # 현재 시점 표본
        o = self.last_obs
        if o is not None and t - float(o["t"]) <= ecfg["k0_stale_s"]:
            k0 = [(float(o["x"]), float(o["z"]), 1.0)]
            basis["k0_source"] = "e01"
        elif future:
            k0 = future[0][1]
            basis["k0_source"] = "e18_first"
        else:
            k0 = []
            basis["k0_source"] = None
        basis["e18_mode"] = "particle_cells" if modes == {"particle_cells"} else ("gaussian_fallback" if modes else None)
        memo = {}  # One frame only. Current slice always runs before future slices.
        t1 = time.perf_counter()
        r0, hold, reps0, bidir0 = self._slice(k0, own_xz, want_hold=True, assumed=assumed, memo=memo) if k0 else (np.zeros(self.n, np.float32),
                                                                                       np.zeros(self.n, bool), [], False)
        if k0 and not reps0:
            degraded.append("ENEMY_OUTSIDE_ANCHORS")     # 적 위치가 앵커 범위 밖 → 현재 위험도 0은 안전이 아님
        t2 = time.perf_counter()
        slices = [(0.0, reps0)]
        rf = np.zeros(self.n, np.float32)
        if future:
            w = time_weights([d for d, _ in future], self.tau)
            for wk, (dt, s) in zip(w, future):
                rk, _, reps, _ = self._slice(s, own_xz, assumed=assumed, memo=memo)
                rf += wk * rk
                slices.append((dt, reps))
        t3 = time.perf_counter()
        risk = integrate(r0, np.clip(rf, 0.0, 1.0), self.lam)
        basis["hourglass_k0"] = bool(bidir0)
        res = RiskMapResult(t, self.seq, self.episode_id, "OK", risk.reshape(self.shape), r0.reshape(self.shape),
                            rf.reshape(self.shape), hold.reshape(self.shape), occ, basis, degraded, slices=slices,
                            timing_ms={"k0": (t2 - t1) * 1e3, "future": (t3 - t2) * 1e3,
                                       "total": (time.perf_counter() - t0) * 1e3,
                                       "n_anchor_evals": len(memo), "n_anchor_requests": sum(len(r) for _, r in slices)})
        return res
