"""
적 추적·예측 모듈 (C1.03 추적 → C1.04 위험판단 으로 넘기는 형태)

칼만 필터 / 파티클 필터 중 무엇을 쓰든 입력·출력이 같음. 바꿀 때는 MODEL 한 줄 (또는 EnemyTracker(model=...)).

    from enemy_track import EnemyTracker
    trk = EnemyTracker(model="kalman")                    # 또는 "particle"
    trk.observe(t=125.48, x=82.4, z=46.1, heading=241.0)  # 인식 결과가 올 때마다 (t = 영상 찍은 시점 sim_time)
                                                          # 속력을 알면 speed=4.2 (m/s) 도 넘김 (선택, 정지 판단용)
    msg = trk.e18(t_now=125.9)                            # C1.04 판단 주기마다 보내는 E18 예측 경로 (팀 합의 범위)
    snap = trk.snapshot(t_now=125.9)                      # (참고) E01·E04·E14 까지 담은 전체 출력. 지금은 안 보냄

C1.04 'Feature 제공 가능 여부 협의서 v0.2' 에서 인식·추적팀(C1.03)에 요청한 항목과의 대응
  E01 적 위치·불확실성      → snap["enemy_track"]  x, z, cov[xx, xz, zz] (m, m²)
  E14 트랙 상태·최종 관측   → snap["enemy_track"]  track_id, state(observed/predicted/lost), predicted, t_last, t_first
  E04 적 속도·진행 방향     → snap["enemy_velocity"] speed(m/s), heading(°), cov[vxx, vxz, vzz]
  E18 적 예측 경로          → snap["enemy_path"]   앞으로 PATH_H 초, PATH_STEP 초 간격 위치 + 시점별 cov
  O02 적 차체 방위          → snap["enemy_body"]   인식 모듈이 준 값을 그대로 전달 (az, sigma). 없으면 null
  E07 적 포구 방위          → 이 모듈은 추정하지 않음 (인식 모듈 담당). 항상 null
협의서 4장 공통 규칙
  - JSON, 생성 시각 t_gen = sim_time, episode_id 동봉, 추정 못 한 값은 null (0·이전 값으로 채우지 않음)
  - 추적 예측값은 predicted = true (마지막 실제 관측 이후 시점이면 true)
  - 방위 0° = +z, 시계 방향, 0~360°.  위치 공분산 [xx, xz, zz]
C1.04 설계기준서 반영
  - 관찰자 원칙: 운용 입력은 인식 결과(source="perception"). 시뮬레이터 정답값은 평가용(source="truth")으로만
  - 받은 값 검사: 숫자 아님 / 높이 이상(맵 밖 추락, y≈-2000 사례) / 이동 범위에서 크게 벗어남 / 시간 역전 → 버리고 이유 기록
  - Restart → 새 에피소드, 이전 정보 버림. 판단 기준 (위가 우선)
      1) C1.01 이 /init 을 받아 on_sim_restart() 호출, 또는 관측에 붙은 episode_id 가 바뀜
      2) 1) 이 한 번도 없을 때만: 시각이 RESTART_BACK 넘게, 또는 RESTART_T0 미만으로 되돌아감
"""

from __future__ import annotations

import json
import math
import os

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.area import AREA
from tank_autonomy.sense.tracking.enemy_predictor.particle_predictor import ParticlePredictor

SCHEMA = "enemy_track/1"
SOURCE = "C1.03"
MODEL = "particle"  # 2026-12-15 평가 결과로 파티클 필터 채택

PATH_H = 10.0  # E18 예측 지평 H (초). 협의서 TBD-33 → C1.04 와 합의 후 수정
PATH_STEP = 1.0  # E18 예측 점 간격 (초)
# 마지막 관측이 이 시간(초) 안이면 state="observed" (협의서 최신성 한계 3 × 0.5 s)
OBSERVED_WITHIN = 1.5
# 이 시간(초) 넘게 안 보이면 state="lost" → 위치·경로 null (기준 미정, C1.04 와 협의)
LOST_AFTER = 30.0
PREDICTED_EPS = 0.05  # 마지막 관측 이후 이 시간(초) 넘게 지난 값은 predicted = true
# 추정 속력이 이보다 작으면 진행 방향 = null (정지 중엔 방향이 의미 없음)
MIN_SPEED_FOR_HEADING = 0.5

AREA_TOL = 15.0  # 이동 범위에서 이만큼(m) 넘게 벗어난 관측은 이상값
Y_VALID = (3.0, 60.0)  # 적 높이 y 정상 범위 (평지 y ≈ 8.6)
# 인식 confidence 가 이보다 낮은 관측은 버림 (confidence 를 안 주면 검사 안 함)
MIN_CONFIDENCE = 0.2
RESTART_BACK = 1.0  # sim_time 이 이만큼(초) 넘게 되돌아가면 Restart 로 보고 새 에피소드
# (관측 주기 0.5 s 라 1 s 넘게 순서가 뒤바뀌는 일은 없다고 봄)
# 되돌아간 시각이 이 값(초) 미만이면 폭과 상관없이 Restart (판 시작 직후 Restart 대비)
RESTART_T0 = 2.0
# 시뮬레이터 Restart 신호(/init)를 받으면 on_sim_restart() 를 부르는 게 가장 확실 (부르면 위 추측 규칙은 꺼짐)
# calibrate.py 가 만드는 dt별 반경(공분산) 보정 배율. 없으면 보정 없이
CALIB_FILE = "calibration.json"


def _ok(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _cov3(C):
    C = np.asarray(C, dtype=float)
    return [round(float(C[0, 0]), 4), round(float(C[0, 1]), 4), round(float(C[1, 1]), 4)]


def _r(v, nd=3):
    return None if v is None else round(float(v), nd)


class EnemyTracker:
    def __init__(
        self,
        model: str = MODEL,
        area: tuple[float, float, float, float] = AREA,
        path_h: float = PATH_H,
        path_step: float = PATH_STEP,
        calib_file: str | None = CALIB_FILE,
        allow_truth: bool = False,
        **model_params: object,
    ) -> None:
        """allow_truth: source="truth"(시뮬레이터 정답값) 관측을 받을지. 평가·개발 코드에서만 True.
        운용 경로는 기본값 False 그대로 → 정답값이 필터에 들어가지 않음 (관찰자 원칙)"""
        if model not in ("kalman", "particle"):
            raise ValueError("model 은 'kalman' 또는 'particle'")
        self.model = model
        self.area = area
        self.path_h, self.path_step = float(path_h), float(path_step)
        self.model_params = model_params
        self.allow_truth = bool(allow_truth)
        self.cov_scale = self._load_calib(calib_file)  # {dt: 반경 배율}. 공분산에는 배율² 를 곱함
        self.episode_n = 0
        self.track_n = 0
        self.rejects = []
        self.past_episode_ids: set[str] = set()
        # True 가 되면 (on_sim_restart() 를 한 번이라도 불렀거나 observe 에 episode_id 가 왔으면)
        # Restart 는 그 신호로만 판단하고, 시각이 되돌아간 관측은 '늦게 온 관측'으로 버림
        self.explicit_restart = False
        self.episode_id = None
        self.new_episode()

    # ------------------------------------------------------------------ 에피소드·설정
    def new_episode(self, episode_id: str | None = None) -> None:
        """에피소드 시작. 이전 판의 트랙·필터 상태를 모두 버림."""
        if self.episode_id is not None:
            self.past_episode_ids.add(self.episode_id)
        self.episode_n += 1
        self.episode_id = episode_id or f"ep-{self.episode_n:04d}"
        self._new_track()

    def on_sim_restart(self, episode_id: str | None = None) -> None:
        """시뮬레이터 연동(C1.01)이 /init (프로그램 시작·Restart) 을 받으면 부르는 함수.

        한 번이라도 부르면 그 뒤로는 이 신호(또는 observe 의 episode_id)로만 새 판을 시작하고,
        시각이 되돌아간 관측은 Restart 로 추측하지 않고 '늦게 온 관측'으로 버림.
        episode_id 를 주면 그 값을 E18 의 episode_id 로 씀 (C1.01 이 판 번호를 정할 때).
        """
        self.explicit_restart = True
        if episode_id is None and self.n_obs == 0:
            return  # 아직 관측이 하나도 없는 판 (프로그램 시작 직후 /init) → 번호를 새로 늘리지 않음
        self.new_episode(episode_id)

    def _new_track(self):
        if self.model == "kalman":
            from tank_autonomy.sense.tracking.enemy_predictor.kalman_predictor import (
                EnemyKF,  # 칼만을 쓸 때만 필요 (파티클만 쓰면 이 파일 없어도 됨)
            )

            self.m = EnemyKF(**dict({"map_bounds": self.area}, **self.model_params))
        else:
            self.m = ParticlePredictor(**dict({"bounds": self.area}, **self.model_params))
        self.track_id = None
        self.t_first = None
        self.last = None  # 마지막으로 받아들인 관측
        self.n_obs = 0

    def _load_calib(self, path):
        if path and not os.path.isabs(path):
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)), path)
        if not path or not os.path.exists(path):
            return {}
        with open(path, encoding="utf-8") as f:
            d = json.load(f).get(self.model, {})
        return {float(k): float(v) for k, v in d.items()}

    def _s2(self, h):
        """예측 시점 h 초(마지막 관측 기준)의 공분산 배율 (= 반경 배율²). 보정표 사이는 선형 보간."""
        if not self.cov_scale or h <= 0:
            return 1.0
        ks = sorted(self.cov_scale)
        return float(np.interp(h, ks, [self.cov_scale[k] for k in ks])) ** 2

    def _reject(self, t, reason):
        self.rejects.append({"episode_id": self.episode_id, "t": t, "reason": reason})
        self.rejects = self.rejects[-200:]
        return {"accepted": False, "reason": reason}

    # ------------------------------------------------------------------ 입력
    def observe(
        self,
        t: float,
        x: float,
        z: float,
        heading: float | None = None,
        heading_sigma: float | None = None,
        y: float | None = None,
        sigma_pos: float | None = None,
        source: str = "perception",
        speed: float | None = None,
        confidence: float | None = None,
        heading_flip: float | None = None,
        episode_id: str | None = None,
    ) -> dict:
        """적 관측 1회 (인식 결과). 반환 {"accepted": bool, "reason": str|None}

        t        영상을 찍은 시점의 sim_time (초)        x, z   적 월드 좌표 (m)
        heading  적 차체 방위 (°, 0° = +z, 시계방향). 모르면 None
        heading_sigma, sigma_pos  인식 모듈이 주는 오차 표준편차 (°, m). 두 모델 모두 관측 오차로 씀
                 (파티클: 가능도 폭을 넓히고 파티클을 그만큼 흩뿌림 / 칼만: 관측 잡음 R)
        confidence   (선택) 인식 신뢰 점수 0~1. MIN_CONFIDENCE 미만이면 버림, 그 이상이면 낮을수록 약하게 반영
        heading_flip (선택) 차체 방향이 180° 뒤집혀 있을 확률 0~1 (인식팀 정확도 시험의 '뒤집힌 비율')
        y        (선택) 적 높이. 있으면 이상값 검사
        source   "perception" (운용) / "truth" (평가·개발용 정답값)
        speed    (선택) 적 속력 (m/s). 있으면 파티클 필터가 정지/이동 판단에 씀 → 멈춘 적 예측 오차 크게 줄어듦
        episode_id (선택) 이 관측이 찍힌 판의 번호 (C1.01 이 /init 마다 새로 정해 관측에 붙일 때).
                 지금 판과 다르면 새 판 시작, 이미 끝난 판 번호면 '이전 판 관측'으로 버림
        """
        if source == "truth" and not self.allow_truth:
            return self._reject(
                t,
                "정답값(source=truth) 관측은 운용에서 받지 않음 (관찰자 원칙, 평가용은 allow_truth=True)",
            )
        if not (_ok(t) and _ok(x) and _ok(z)):
            return self._reject(t, "시각 또는 위치가 숫자가 아님")
        heading = float(heading) % 360.0 if _ok(heading) else None
        speed = max(0.0, float(speed)) if _ok(speed) else None
        if _ok(y) and not (Y_VALID[0] <= y <= Y_VALID[1]):
            return self._reject(t, f"높이 이상 y={y:.1f} (맵 밖 추락 의심)")
        a, tol = self.area, AREA_TOL
        if not (a[0] - tol <= x <= a[1] + tol and a[2] - tol <= z <= a[3] + tol):
            return self._reject(t, f"이동 범위에서 {tol:.0f}m 넘게 벗어남 ({x:.1f}, {z:.1f})")
        conf = float(confidence) if _ok(confidence) else None
        if (
            conf is not None and conf < MIN_CONFIDENCE
        ):  # 버릴 관측은 트랙·에피소드를 건드리기 전에 거름
            return self._reject(t, f"인식 신뢰도 낮음 confidence={conf:.2f}")
        if episode_id is not None:
            self.explicit_restart = True
            if episode_id in self.past_episode_ids:
                return self._reject(t, f"이미 끝난 판({episode_id})의 관측")
            if episode_id != self.episode_id:
                self.new_episode(episode_id)
        if self.last is not None:
            back = self.last["t"] - t
            if not self.explicit_restart and (back > RESTART_BACK or (back > 0 and t < RESTART_T0)):
                self.new_episode()  # Restart 신호가 없을 때만: 시각이 되돌아감 = Restart 로 추측
            elif back >= 0:
                return self._reject(
                    t, "이전 관측보다 늦지 않은 시각 (늦게 온 관측·순서 뒤바뀜·중복)"
                )
            elif t - self.last["t"] > LOST_AFTER:
                self._new_track()  # 너무 오래 놓쳤다가 다시 보면 새 트랙
        sp = float(sigma_pos) if _ok(sigma_pos) and sigma_pos >= 0 else None
        sh = float(heading_sigma) if _ok(heading_sigma) and heading_sigma >= 0 else None
        fl = min(max(float(heading_flip), 0.0), 1.0) if _ok(heading_flip) else None
        # 인식 오차는 이번 관측에만 넘김 (모델 설정을 바꾸지 않음 → 다음 관측에 남지 않음)
        self.m.update(
            float(t),
            float(x),
            float(z),
            heading,
            speed,
            sigma_pos=sp,
            sigma_heading=sh,
            heading_flip=fl,
            confidence=conf,
        )
        if self.track_id is None:
            self.track_n += 1
            self.track_id = self.track_n
            self.t_first = float(t)
        self.last = {
            "t": float(t),
            "x": float(x),
            "z": float(z),
            "heading": heading,
            "heading_sigma": float(heading_sigma) if _ok(heading_sigma) else None,
            "source": source,
        }
        self.n_obs += 1
        return {"accepted": True, "reason": None}

    # ------------------------------------------------------------------ 모델별 상태 계산
    def _state_at(self, hs):
        """마지막 관측 기준 hs 초 뒤의 [(x, z, cov2x2, vel(vx,vz), vcov2x2)] (보정 배율 적용)."""
        out = []
        if self.model == "kalman":
            for h in hs:
                s, P = self.m._propagate(self.m.s, self.m.P, h)
                k = self._s2(h)
                b = self.area
                x = min(max(float(s[0]), b[0]), b[1])
                z = min(max(float(s[1]), b[2]), b[3])
                out.append((x, z, P[:2, :2] * k, (float(s[2]), float(s[3])), P[2:, 2:]))
        else:
            rng = np.random.default_rng(12345)
            st, prev = self.m.state, 0.0
            res = {}
            for h in sorted(set(hs)):
                st = self.m._propagate(st, h - prev, rng) if h > prev else st
                prev = h
                pts = np.c_[st["x"], st["z"]]
                c = pts.mean(0)
                v = np.where(st["stop"], 0.0, st["v"])
                hr = np.radians(st["h"])
                vel = np.c_[v * np.sin(hr), v * np.cos(hr)]
                res[h] = (
                    float(c[0]),
                    float(c[1]),
                    np.cov(pts.T) * self._s2(h),
                    tuple(float(u) for u in vel.mean(0)),
                    np.cov(vel.T),
                )
            out = [res[h] for h in hs]
        return out

    # ------------------------------------------------------------------ 출력
    def state(self, t_now: float) -> str | None:
        if self.last is None:
            return None
        age = t_now - self.last["t"]
        if age < -1e-6:
            return None
        return (
            "observed" if age <= OBSERVED_WITHIN else ("predicted" if age <= LOST_AFTER else "lost")
        )

    def snapshot(self, t_now: float) -> dict:
        """C1.04 에 보낼 적 정보 묶음 (t_now = 지금 sim_time). JSON 으로 그대로 직렬화 가능."""
        st = self.state(t_now)
        snap = {
            "schema": SCHEMA,
            "source": SOURCE,
            "model": self.model,
            "t_gen": _r(t_now),
            "episode_id": self.episode_id,
            "enemy_track": None,
            "enemy_velocity": None,
            "enemy_path": None,
            "enemy_body": None,
            "muzzle": None,
            "quality": "NO_TRACK" if st is None else ("LOST" if st == "lost" else "OK"),
            "diag": {
                "n_obs": self.n_obs,
                "n_rejected": len(self.rejects),
                "last_reject": self.rejects[-1] if self.rejects else None,
                "cov_calibrated": bool(self.cov_scale),
                "obs_source": None if self.last is None else self.last["source"],
            },
        }
        if st is None:
            return snap
        lo, age = self.last, max(0.0, float(t_now) - self.last["t"])
        trk = {
            "track_id": self.track_id,
            "state": st,
            "predicted": bool(age > PREDICTED_EPS),
            "t_last": _r(lo["t"]),
            "t_first": _r(self.t_first),
            "age_s": _r(age),
            "x": None,
            "z": None,
            "cov": None,
        }
        snap["enemy_track"] = trk
        if lo["heading"] is not None:  # O02: 인식이 준 차체 방위 그대로 (마지막 관측 시점 값)
            snap["enemy_body"] = {
                "az": _r(lo["heading"], 2),
                "sigma": lo["heading_sigma"],
                "t": _r(lo["t"]),
            }
        if st == "lost":
            return snap

        n = round(self.path_h / self.path_step)
        path_dt = [self.path_step * (i + 1) for i in range(n)]
        hs = [age] + [age + d for d in path_dt]
        S = self._state_at(hs)
        x, z, C, vel, VC = S[0]
        trk.update({"x": _r(x), "z": _r(z), "cov": _cov3(C)})
        sp = math.hypot(*vel)
        snap["enemy_velocity"] = {
            "vx": _r(vel[0]),
            "vz": _r(vel[1]),
            "speed": _r(sp),
            "heading": _r(math.degrees(math.atan2(vel[0], vel[1])) % 360.0, 2)
            if sp >= MIN_SPEED_FOR_HEADING
            else None,
            "cov": _cov3(VC),
            "predicted": True,
        }
        snap["enemy_path"] = {
            "horizon_s": self.path_h,
            "step_s": self.path_step,
            "points": [
                {
                    "dt": _r(d),
                    "t": _r(t_now + d),
                    "x": _r(p[0]),
                    "z": _r(p[1]),
                    "cov": _cov3(p[2]),
                    "radius95": _r(math.sqrt(5.991 * float(np.linalg.eigvalsh(p[2]).max()))),
                }
                for d, p in zip(path_dt, S[1:])
            ],
        }
        return snap

    # ------------------------------------------------------------------ E18 만 보내는 출력 (팀 합의: 우리 쪽은 E18 만 제공)
    def e18(self, t_now: float) -> dict:
        """C1.04 에 보내는 E18 적 예측 경로 (팀 회의 결론: 추적 쪽은 E18 만 제공, E01 등은 인식팀).

        {"feature": "E18", "source", "model", "t_gen", "episode_id",
         "t_last":   예측의 바탕이 된 마지막 실제 관측 sim_time (오래될수록 예측을 덜 믿어야 함),
         "horizon_s", "step_s",
         "points": [{"dt", "t", "x", "z", "cov": [xx, xz, zz], "radius95"}, ...],
         "status": "OK" | "NO_TRACK" | "LOST"}
        적을 본 적 없거나(NO_TRACK) 너무 오래 놓쳤으면(LOST) points = null
        """
        full = self.snapshot(t_now)
        st = full["quality"]
        path = full["enemy_path"]
        return {
            "feature": "E18",
            "schema": SCHEMA,
            "source": SOURCE,
            "model": self.model,
            "t_gen": full["t_gen"],
            "episode_id": full["episode_id"],
            "t_last": None if full["enemy_track"] is None else full["enemy_track"]["t_last"],
            "horizon_s": self.path_h,
            "step_s": self.path_step,
            "points": None if path is None else path["points"],
            "status": st,
        }
