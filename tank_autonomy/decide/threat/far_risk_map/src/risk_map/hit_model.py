"""명중 가능성 점수 모듈 (교체 가능).

계약 (설계 v0.4 3.4절)
  score(d, dh) -> ndarray [0, 1]
    d  : 적-칸 수평거리 (m)
    dh : 칸 지면 − 적 포구 높이 (m)   (적 포구 높이 = 적 지면 + 엔진 eye_height_m)
  입력 칸은 엔진이 '보임 ∧ 탄도 가능 ∧ 사거리 원'으로 판정한 칸뿐이다. 모델은 가시선·사거리·고저각 한계를 다시 반영하지 않는다.
  output_semantics: "relative_score" (보정 전) | "probability" (실제 명중률 검증 통과 뒤에만)

구현
  physics_v1  시뮬레이터 탄도 기반 비학습 정규화 가중평균 S = Σ w_i s_i / Σ w_i
              s_az 수평 각창(아군 폭)  s_el 수직 각창(몸체 지면~2·target_height를 맞히는 발사각 폭)  s_tf 비행시간
              탄도는 엔진 zones/los.py::ballistic_angles를 그대로 호출한다. (d, dh) 표로 미리 계산.
  constant    상수 (시험·비교용)
  외부        설정 hit.impl = "패키지.모듈:클래스" → 클래스(설정 dict)로 만들고 같은 계약을 따른다 (추후 학습 모델 교체용)
"""
from __future__ import annotations

import importlib
import math

import numpy as np
from scipy.special import erf

from risk_engine.zones.los import ballistic_angles  # noqa: E402


class HitLikelihoodModel:
    model_id = "base"
    model_version = "0"
    output_semantics = "relative_score"

    def score(self, d: np.ndarray, dh: np.ndarray) -> np.ndarray:  # pragma: no cover - 인터페이스
        raise NotImplementedError

    def describe(self) -> dict:
        return {"model_id": self.model_id, "model_version": self.model_version,
                "output_semantics": self.output_semantics}


class ConstantHitModel(HitLikelihoodModel):
    model_id = "constant"
    model_version = "1"

    def __init__(self, value: float = 1.0):
        if not 0.0 <= value <= 1.0:
            raise ValueError("상수 명중 가능성은 0~1")
        self.value = float(value)

    def score(self, d, dh):
        return np.full(np.shape(d), self.value, np.float32)


class PhysicsHitModelV1(HitLikelihoodModel):
    model_id = "physics_v1"
    model_version = "0.1"

    def __init__(self, p: dict, muzzle_speed: float, gravity: float, target_height_m: float, eye_height_m: float):
        self.p = dict(p)
        self.v, self.g, self.ht, self.eye = float(muzzle_speed), float(gravity), float(target_height_m), float(eye_height_m)
        self.ds = np.arange(0.0, p["d_max_m"] + 1e-9, p["d_step_m"])
        self.hs = np.arange(p["dh_min_m"], p["dh_max_m"] + 1e-9, p["dh_step_m"])
        D, H = np.meshgrid(self.ds, self.hs, indexing="ij")
        comp = self.components(D, H)
        self.table = self.combine(comp).astype(np.float32)
        self.tables = {k: v.astype(np.float32) for k, v in comp.items()}

    # 직접 계산 (표 생성·시험용)
    def components(self, d, dh) -> dict:
        p = self.p
        d = np.maximum(np.asarray(d, float), 1.0)
        dh = np.asarray(dh, float)
        w_az = 2.0 * np.degrees(np.arctan((p["own_width_m"] / 2.0) / d))
        s_az = erf((w_az / 2.0) / (math.sqrt(2.0) * p["sigma_az_deg"]))
        lo_bot, _ = ballistic_angles(d, dh, self.v, self.g)
        lo_top, _ = ballistic_angles(d, dh + 2.0 * self.ht, self.v, self.g)
        top = np.where(np.isnan(lo_top), 45.0, lo_top)               # 위쪽이 닿지 않으면 45°까지를 창으로 (원거리 표에서 드묾)
        w_el = np.where(np.isnan(lo_bot), 0.0, np.clip(top - lo_bot, 0.0, None))
        s_el = erf((w_el / 2.0) / (math.sqrt(2.0) * p["sigma_el_deg"]))
        th = np.radians(np.nan_to_num(ballistic_angles(d, dh + self.ht, self.v, self.g)[0]))   # 몸체 중심을 향한 낮은 발사각
        tf = d / (self.v * np.cos(th))
        # 기준: 평지(칸 지면 = 적 지면) d_max에서의 비행시간
        th_max = np.radians(float(np.nan_to_num(ballistic_angles(np.array(p["d_max_m"]), np.array(self.ht - self.eye),
                                                                self.v, self.g)[0])))
        tf_max = p["d_max_m"] / (self.v * math.cos(th_max))
        s_tf = np.clip(1.0 - tf / tf_max, 0.0, 1.0)
        return {"s_az": s_az, "s_el": s_el, "s_tf": s_tf}

    def combine(self, comp: dict) -> np.ndarray:
        p = self.p
        w = np.array([p["w_az"], p["w_el"], p["w_tf"]], float)
        if (w < 0).any() or w.sum() <= 0:
            raise ValueError("명중 가능성 가중치는 0 이상, 합 > 0")
        s = w[0] * comp["s_az"] + w[1] * comp["s_el"] + w[2] * comp["s_tf"]
        return np.clip(s / w.sum(), 0.0, 1.0)

    def _ij(self, d, dh):
        i = np.clip(np.rint(np.asarray(d) / self.p["d_step_m"]).astype(np.int32), 0, self.ds.size - 1)
        j = np.clip(np.rint((np.asarray(dh) - self.p["dh_min_m"]) / self.p["dh_step_m"]).astype(np.int32), 0, self.hs.size - 1)
        return i, j

    def score(self, d, dh):
        i, j = self._ij(d, dh)
        return self.table[i, j]

    def describe(self) -> dict:
        out = super().describe()
        out["params"] = {k: self.p[k] for k in ("sigma_az_deg", "sigma_el_deg", "own_width_m", "w_az", "w_el", "w_tf")}
        return out


def make_hit_model(rm_cfg: dict, engine_cfg: dict) -> HitLikelihoodModel:
    h = rm_cfg["hit"]
    impl = h["impl"]
    zc = engine_cfg["zones"]
    if impl == "physics_v1":
        return PhysicsHitModelV1(h["physics_v1"], zc["muzzle_speed_m_s"], zc["gravity_m_s2"], zc["target_height_m"],
                                 zc["eye_height_m"])
    if impl == "constant":
        return ConstantHitModel(h.get("constant", {}).get("value", 1.0))
    if ":" in impl:
        mod, cls = impl.split(":", 1)
        obj = getattr(importlib.import_module(mod), cls)(h.get(cls, {}))
        if not hasattr(obj, "score"):
            raise TypeError(f"{impl}: score(d, dh) 없음")
        return obj
    raise ValueError(f"알 수 없는 hit.impl: {impl}")
