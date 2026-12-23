"""가짜 인식 결과 생성기. 인식팀 값이 오기 전 개발·시험용으로만 쓴다.

GT 프레임에 잡음을 섞어 perception.tracks/0-assumed 형식(A-01) 메시지를 만든다. 모든 메시지에 "synthetic": true와
잡음 설정을 넣는다. 잡음 σ가 0이면 GT가 그대로 새어 들어가므로 0을 허용하지 않는다.
소실 구간(원거리 시나리오)은 hidden(t) 함수로 준다: True인 동안은 PREDICTED(등속 예측)·일정 시간 뒤 LOST.

v0.7.5 모드 (mock_mode가 메시지에 남는다)
  "time_interval"   hidden(t)를 준 경우. 회귀 시험용으로 그대로 보존 (숨은 프레임의 GT로 속도를 계산하는 옛 동작 포함)
  "always_visible"  hidden·visibility 둘 다 없음 (옛 기본 동작)
  "terrain_los"     visibility(g) → (VISIBLE|OCCLUDED|UNKNOWN, 사유)를 준 경우 (evaluation.visibility.TerrainVisibility)
    VISIBLE  → OBSERVED (잡음). 속도는 직전 프레임도 VISIBLE일 때만 그 두 관측 GT로 계산 (숨은 프레임 GT를 쓰지 않음)
    OCCLUDED → 관측 이력이 있으면 PREDICTED(마지막 관측에서 등속), lost_after_s 넘으면 LOST. 최초 관측 전이면 트랙 없음
    UNKNOWN  → OCCLUDED와 같은 상태 진행이지만 트랙·메시지에 visibility=UNKNOWN과 사유를 붙인다 (실제 가림으로 세지 않음)
    가려진 동안 GT는 가림 판정에만 쓰고 위치·속도·포구·고저각을 갱신하지 않는다.
  적 고저각: include_gun_pitch=True일 때만 GT(/info enemyTurretY)를 잡음 없이 gun_pitch_deg로 넣는다 (GT 대조 실험 전용,
    인식 정밀도를 모르므로 잡음을 지어내지 않음). 기준은 gun_pitch_frame(기본 None = 미상, 공식 API에 설명 없음)
"""
from __future__ import annotations

import math
import random
from typing import Callable, Optional

from .ground_truth import GTFrame


class FakePerception:
    def __init__(self, seed: int = 0, sigma_pos_m: float = 1.0, sigma_muzzle_deg: float = 3.0,
                 sigma_body_deg: float = 5.0, confidence: float = 0.9, latency_s: float = 0.2,
                 lost_after_s: float = 3.0, hidden: Optional[Callable[[float], bool]] = None,
                 visibility: Optional[Callable] = None, include_gun_pitch: bool = False,
                 gun_pitch_frame: Optional[str] = None):
        if sigma_pos_m <= 0 or sigma_muzzle_deg <= 0 or sigma_body_deg <= 0:
            raise ValueError("잡음 σ는 0보다 커야 한다 (GT 누출 방지)")
        self.rng = random.Random(seed)
        self.p = dict(seed=seed, sigma_pos_m=sigma_pos_m, sigma_muzzle_deg=sigma_muzzle_deg,
                      sigma_body_deg=sigma_body_deg, confidence=confidence, latency_s=latency_s,
                      lost_after_s=lost_after_s)
        if hidden is not None and visibility is not None:
            raise ValueError("hidden(t)와 visibility는 함께 쓸 수 없다")
        self.mode = "terrain_los" if visibility is not None else "time_interval" if hidden is not None else "always_visible"
        self.visibility = visibility
        self.include_gun_pitch, self.gun_pitch_frame = include_gun_pitch, gun_pitch_frame
        self.prev_vis_gt: Optional[GTFrame] = None   # terrain_los: 직전 프레임이 VISIBLE이었을 때의 GT
        self.hidden = hidden or (lambda t: False)
        self.prev: Optional[GTFrame] = None
        self.last_obs = None          # (t, x, z, speed, heading)
        self.t_first = None

    def step(self, g: GTFrame) -> dict:
        """GT 프레임 하나 → 트랙 메시지 하나 (t_recv는 GT 수신 시각 + latency)."""
        if self.mode == "terrain_los":
            return self._step_terrain(g)
        speed = heading = None
        if self.prev is not None and g.t > self.prev.t:
            dx, dz = g.ex - self.prev.ex, g.ez - self.prev.ez
            dt = g.t - self.prev.t
            speed = math.hypot(dx, dz) / dt
            heading = math.degrees(math.atan2(dx, dz)) % 360.0 if speed > 0.05 else None
        self.prev = g
        s = self.p
        if not self.hidden(g.t):
            n = lambda sd: self.rng.gauss(0.0, sd)   # noqa: E731
            x, z = g.ex + n(s["sigma_pos_m"]), g.ez + n(s["sigma_pos_m"])
            if self.t_first is None:
                self.t_first = g.t
            self.last_obs = (g.t, x, z, speed, heading)
            tr = {"track_id": "T1", "state": "OBSERVED", "t_last_obs": g.t, "t_first_det": self.t_first,
                  "position": {"x": x, "z": z}, "pos_cov": [s["sigma_pos_m"] ** 2, 0.0, s["sigma_pos_m"] ** 2],
                  "velocity": None if speed is None else {"speed": speed, "heading_deg": heading},
                  "muzzle_az_deg": (g.e_turret_az + n(s["sigma_muzzle_deg"])) % 360.0,
                  "muzzle_sigma_deg": s["sigma_muzzle_deg"],
                  "body_az_deg": None if g.e_body_az is None else (g.e_body_az + n(s["sigma_body_deg"])) % 360.0,
                  "cls": "tank", "confidence": s["confidence"]}
            tracks = [tr]
        elif self.last_obs is None:
            tracks = []
        else:
            t0, x0, z0, sp, hd = self.last_obs
            age = g.t - t0
            if age > s["lost_after_s"]:
                tracks = [{"track_id": "T1", "state": "LOST", "t_last_obs": t0, "t_first_det": self.t_first,
                           "position": None, "pos_cov": None, "velocity": None, "muzzle_az_deg": None,
                           "muzzle_sigma_deg": None, "body_az_deg": None, "cls": "tank", "confidence": None}]
            else:
                px, pz = x0, z0
                if sp is not None and hd is not None:
                    px += sp * age * math.sin(math.radians(hd))
                    pz += sp * age * math.cos(math.radians(hd))
                grow = s["sigma_pos_m"] ** 2 + (age * (sp or 0.0)) ** 2 * 0.25
                tracks = [{"track_id": "T1", "state": "PREDICTED", "t_last_obs": t0, "t_first_det": self.t_first,
                           "position": {"x": px, "z": pz}, "pos_cov": [grow, 0.0, grow],
                           "velocity": None if sp is None else {"speed": sp, "heading_deg": hd},
                           "muzzle_az_deg": None, "muzzle_sigma_deg": None, "body_az_deg": None,
                           "cls": "tank", "confidence": None}]
        return {"schema": "perception.tracks/0-assumed", "t_gen": g.t, "tracks": tracks,
                "synthetic": True, "noise": dict(s), "mock_mode": self.mode}

    def _step_terrain(self, g: GTFrame) -> dict:
        s = self.p
        vis, why = self.visibility(g)
        n = lambda sd: self.rng.gauss(0.0, sd)   # noqa: E731
        if vis == "VISIBLE":
            speed = heading = None
            pv = self.prev_vis_gt
            if pv is not None and g.t > pv.t:
                dx, dz = g.ex - pv.ex, g.ez - pv.ez
                speed = math.hypot(dx, dz) / (g.t - pv.t)
                heading = math.degrees(math.atan2(dx, dz)) % 360.0 if speed > 0.05 else None
            self.prev_vis_gt = g
            x, z = g.ex + n(s["sigma_pos_m"]), g.ez + n(s["sigma_pos_m"])
            if self.t_first is None:
                self.t_first = g.t
            self.last_obs = (g.t, x, z, speed, heading)
            tr = {"track_id": "T1", "state": "OBSERVED", "t_last_obs": g.t, "t_first_det": self.t_first,
                  "position": {"x": x, "z": z}, "pos_cov": [s["sigma_pos_m"] ** 2, 0.0, s["sigma_pos_m"] ** 2],
                  "velocity": None if speed is None else {"speed": speed, "heading_deg": heading},
                  "muzzle_az_deg": (g.e_turret_az + n(s["sigma_muzzle_deg"])) % 360.0,
                  "muzzle_sigma_deg": s["sigma_muzzle_deg"],
                  "body_az_deg": None if g.e_body_az is None else (g.e_body_az + n(s["sigma_body_deg"])) % 360.0,
                  "cls": "tank", "confidence": s["confidence"], "visibility": vis, "visibility_reason": why}
            if self.include_gun_pitch and g.e_gun_pitch is not None:
                tr.update(gun_pitch_deg=g.e_gun_pitch, gun_pitch_frame=self.gun_pitch_frame, gun_pitch_source="GT(/info enemyTurretY), 잡음 없음")
            tracks = [tr]
        else:
            self.prev_vis_gt = None
            if self.last_obs is None:
                tracks = []
            else:
                t0, x0, z0, sp, hd = self.last_obs
                age = g.t - t0
                if age > s["lost_after_s"]:
                    tracks = [{"track_id": "T1", "state": "LOST", "t_last_obs": t0, "t_first_det": self.t_first,
                               "position": None, "pos_cov": None, "velocity": None, "muzzle_az_deg": None,
                               "muzzle_sigma_deg": None, "body_az_deg": None, "cls": "tank", "confidence": None,
                               "visibility": vis, "visibility_reason": why}]
                else:
                    px, pz = x0, z0
                    if sp is not None and hd is not None:
                        px += sp * age * math.sin(math.radians(hd))
                        pz += sp * age * math.cos(math.radians(hd))
                    grow = s["sigma_pos_m"] ** 2 + (age * (sp or 0.0)) ** 2 * 0.25
                    tracks = [{"track_id": "T1", "state": "PREDICTED", "t_last_obs": t0, "t_first_det": self.t_first,
                               "position": {"x": px, "z": pz}, "pos_cov": [grow, 0.0, grow],
                               "velocity": None if sp is None else {"speed": sp, "heading_deg": hd},
                               "muzzle_az_deg": None, "muzzle_sigma_deg": None, "body_az_deg": None,
                               "cls": "tank", "confidence": None, "visibility": vis, "visibility_reason": why}]
        meta = getattr(self.visibility, "meta", None)
        return {"schema": "perception.tracks/0-assumed", "t_gen": g.t, "tracks": tracks, "synthetic": True,
                "noise": dict(s), "mock_mode": self.mode, "visibility": vis, "visibility_reason": why,
                "visibility_meta": meta}
