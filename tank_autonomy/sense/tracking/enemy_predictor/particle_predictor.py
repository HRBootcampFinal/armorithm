"""
적 전차 경로 예측 - 파티클 필터 (범용)

아이디어
  적의 '숨은 상태'(속력, 회전 성향, 정지 여부)에 대한 가설을 파티클 N개로 들고 있음.
  위치·차체 방향은 목격값을 그대로 쓰고, 목격 때마다 "지난 목격에서 출발한 파티클이 지금 위치에 얼마나
  가깝게 도착했는지"로 가중치를 매겨 잘 맞힌 가설을 남김 (리샘플링).
  예측은 파티클들을 dt 초 굴려서 생긴 점 구름. 중심 = 평균, 반경 = 중심에서의 거리 95% 분위.

움직임 가정 (적의 목적지는 모른다고 가정)
  - 속력: 파티클마다 v ~ N(v_mean, v_sd)
  - 회전 속도: 무작위로 천천히 변함 (평균 0, 표준편차 w_sd °/s, 시간상수 w_tau 초)
  - 가끔 정지 (초당 p_stop), 정지 중 가끔 출발 (초당 p_go)
  - 이동 범위(area.py) 경계 8m 안쪽에서 바깥을 향하면 범위 중앙 쪽으로 회전, 경계 밖으로는 못 나감

인식 오차 반영 (관측마다 줄 수 있음, 안 주면 DEFAULTS 값. 기본값은 오차 0 = 정답 입력 → 이전 버전과 결과 동일)
  - sigma_pos (m)     : 가능도 폭을 √(sigma_lik² + sigma_pos²) 로 넓히고, 리샘플링 뒤 파티클 위치를
                        관측값에 고정하지 않고 N(관측값, sigma_pos²) 로 흩뿌림 → 인식 오차가 예측 반경에 들어감
  - sigma_heading (°) : 방향 가능도 폭을 √(sigma_head_lik² + sigma_heading²) 로 넓히고, 방향 재설정 때 그만큼 흩뿌림
  - heading_flip      : 방향이 180° 뒤집혀 올 확률. 가능도를 '맞는 방향/뒤집힌 방향' 혼합으로 계산하고,
                        재설정 때 그 비율만큼 파티클을 반대 방향으로 둠
  - confidence (0~1)  : 이번 관측의 반영 세기 (1 = 그대로). 두 군데에 씀
                        ① 로그 가능도에 confidence 를 곱해 가중치를 약하게 함
                        ② 리샘플링 뒤 위치·방향을 관측값으로 다시 놓는 파티클은 confidence 비율만큼만.
                           나머지 (1 - confidence) 는 전파된 위치·방향을 그대로 유지 (관측이 틀렸을 가능성)
                        너무 낮은 관측을 버리는 건 enemy_track.py (MIN_CONFIDENCE)
  - heading=None      : 방향 정보 없이 위치만으로 갱신 (첫 관측이면 방향을 무작위로 둠)

입력/출력은 EnemyKF 와 같음
    pf = ParticlePredictor()
    pf.update(t, x, z, heading)
    pf.update(t, x, z, heading, sigma_pos=4.0, sigma_heading=15.0, confidence=0.8)   # 인식 결과
    pf.predict([1, 5, 10]) → [{"dt", "t", "x", "z", "radius95", "cov", "samples"}, ...]
    samples = (N, 2) 예측 점들 → A* 격자 칸별 위험 확률 P = 칸 안에 든 점 비율
"""

from __future__ import annotations

import math

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.area import AREA

DEFAULTS = {
    "n": 600,  # 파티클 수 (많을수록 정확·느림)
    "v_mean": 11.5,  # 이동 속력 평균 (m/s). eval_particle.py 가 수집 데이터에서 다시 맞춤
    "v_sd": 2.0,  # 속력 표준편차
    "w_sd": 25.0,  # 회전 속도 표준편차 (°/s)
    "w_tau": 3.0,  # 회전 속도가 바뀌는 시간상수 (초)
    "p_stop": 0.04,  # 초당 정지 확률
    "p_go": 0.2,  # 정지 중 초당 출발 확률 (평균). 파티클마다 p_go_min~p_go_max 사이에서 따로 뽑아
    # "오래 서 있는 적" 가설도 함께 들고 감 → 멈춘 적이 계속 멈춰 있으면 그 가설이 살아남음
    "p_go_min": 0.005,  # 가장 오래 서 있는 가설 (평균 200초 정지)
    "p_go_max": 0.3,
    "stop_speed": 1.0,  # 목격 때 enemySpeed 가 이 값(m/s) 미만이면 '정지 중'으로 봄
    "speed_lik": 0.05,  # 목격 속력과 정지/이동 상태가 안 맞는 파티클의 가중치 배수
    "sigma_lik": 12.0,  # 목격 위치 가능도 폭 (m). 작으면 가설을 빨리 좁히지만 틀린 가설만 남을 위험
    "sigma_head_lik": 40.0,  # 차체 방향 가능도 폭 (도)
    "fresh_ratio": 0.1,  # 목격마다 새로 뽑는 파티클 비율 (행동이 바뀌어도 따라가게)
    "step": 0.5,  # 시뮬레이션 간격 (초)
    # --- 인식 오차 (인식팀 결과가 들어올 때). 기본값이면 이전 버전과 똑같이 동작 (정답 입력 가정)
    "sigma_pos": 0.0,  # 위치 관측 오차 표준편차 (m). 관측마다 update(sigma_pos=...) 로 덮어씀
    "sigma_heading": 0.0,  # 차체 방향 관측 오차 표준편차 (도)
    "heading_flip": 0.0,  # 차체 방향이 180° 뒤집혀 들어올 확률 (0~1, 인식팀 '뒤집힌 비율')
    "bounds": AREA,
    "seed": 0,
}


def _summary(pts):
    c = pts.mean(0)
    d = np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1])
    r = float(np.quantile(d, 0.95))
    cov = np.cov(pts.T)
    return float(c[0]), float(c[1]), r, cov


class ParticlePredictor:
    def __init__(self, **params: object) -> None:
        self.p = dict(DEFAULTS)
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"모르는 설정: {unknown}")
        self.p.update(params)
        self.reset()

    def reset(self) -> None:
        self.rng = np.random.default_rng(self.p["seed"])
        self.state = None
        self.t = None

    def _headings(self, h, n, sh, flip):
        """관측 방향 h 주변으로 n 개 방향을 뽑음. h=None 이면 무작위, flip 비율만큼 180° 반대."""
        r = self.rng
        if h is None:
            return r.uniform(0, 360, n)
        out = np.full(n, h, float) + r.normal(0, math.hypot(5.0, sh), n)
        if flip > 0:
            out = np.where(r.random(n) < flip, out + 180.0, out)
        return out

    def _positions(self, x, z, n, sp):
        if sp > 0:
            return x + self.rng.normal(0, sp, n), z + self.rng.normal(0, sp, n)
        return np.full(n, x, float), np.full(n, z, float)

    def _init_particles(self, x, z, h, sp=0.0, sh=0.0, flip=0.0):
        n, r, p = self.p["n"], self.rng, self.p
        px, pz = self._positions(x, z, n, sp)
        return {
            "x": px,
            "z": pz,
            "h": self._headings(h, n, sh, flip),
            "v": np.clip(r.normal(p["v_mean"], p["v_sd"], n), 0, 25),
            "w": r.normal(0, p["w_sd"], n),
            "stop": r.random(n) < 0.15,
            "go": np.exp(r.uniform(math.log(p["p_go_min"]), math.log(p["p_go_max"]), n)),
        }

    def _propagate(self, st, dur, rng):
        st = {k: v.copy() for k, v in st.items()}
        p, b, n = self.p, self.p["bounds"], len(st["x"])
        nsteps = max(1, round(dur / p["step"]))
        dt = dur / nsteps
        a = math.exp(-dt / p["w_tau"])
        for _ in range(nsteps):
            st["w"] = a * st["w"] + math.sqrt(1 - a * a) * p["w_sd"] * rng.standard_normal(n)
            go = st["stop"] & (rng.random(n) < st["go"] * dt)
            halt = (~st["stop"]) & (rng.random(n) < p["p_stop"] * dt)
            st["stop"] = (st["stop"] & ~go) | halt
            if b is not None:
                cx, cz = (b[0] + b[1]) / 2, (b[2] + b[3]) / 2
                near = (
                    (st["x"] < b[0] + 8)
                    | (st["x"] > b[1] - 8)
                    | (st["z"] < b[2] + 8)
                    | (st["z"] > b[3] - 8)
                )
                err = (
                    np.degrees(np.arctan2(cx - st["x"], cz - st["z"])) - st["h"] + 180
                ) % 360 - 180
                st["w"] = np.where(near & (np.abs(err) > 60), np.sign(err) * 60.0, st["w"])
            v = np.where(st["stop"], 0.0, st["v"])
            st["h"] = st["h"] + st["w"] * dt * (v > 0.3)
            hr = np.radians(st["h"])
            st["x"] = st["x"] + v * np.sin(hr) * dt
            st["z"] = st["z"] + v * np.cos(hr) * dt
            if b is not None:
                st["x"] = np.clip(st["x"], b[0], b[1])
                st["z"] = np.clip(st["z"], b[2], b[3])
        return st

    def _apply_speed(self, st, speed, mask=None):
        """목격 속력으로 지금 정지 중인지 맞춤: 정지면 stop=True, 움직이면 stop=False 이고 속력 가설을 목격값 쪽으로.
        mask 가 있으면 그 파티클만 바꿈 (confidence 가 낮아 관측을 따르지 않는 파티클은 그대로)."""
        if speed is None:
            return st
        n, r = len(st["x"]), self.rng
        m = np.ones(n, bool) if mask is None else mask
        if speed < self.p["stop_speed"]:
            st["stop"] = np.where(m, True, st["stop"])
        else:
            st["stop"] = np.where(m, False, st["stop"])
            v_obs = np.clip(0.5 * st["v"] + 0.5 * speed + r.normal(0, 0.5, n), 0, 25)
            st["v"] = np.where(m, v_obs, st["v"])
        return st

    def update(
        self,
        t: float,
        x: float,
        z: float,
        heading: float | None = None,
        speed: float | None = None,
        sigma_pos: float | None = None,
        sigma_heading: float | None = None,
        heading_flip: float | None = None,
        confidence: float | None = None,
    ) -> None:
        """목격 1회 반영. speed(enemySpeed, m/s)가 있으면 정지 여부 판단에 씀. 인식 오차 인자는 위 설명 참고."""
        p, n, r = self.p, self.p["n"], self.rng
        sp = float(p["sigma_pos"] if sigma_pos is None else sigma_pos)
        sh = float(p["sigma_heading"] if sigma_heading is None else sigma_heading)
        fl = float(p["heading_flip"] if heading_flip is None else heading_flip)
        conf = 1.0 if confidence is None else min(max(float(confidence), 0.0), 1.0)
        if self.state is None or t < self.t - 1e-6:  # 첫 목격 / 맵 재시작
            self.state, self.t = (
                self._apply_speed(self._init_particles(x, z, heading, sp, sh, fl), speed),
                t,
            )
            return
        st = self._propagate(self.state, t - self.t, r)
        lik = math.hypot(p["sigma_lik"], sp)  # 인식 위치 오차만큼 가능도 폭을 넓힘
        logw = -0.5 * ((st["x"] - x) ** 2 + (st["z"] - z) ** 2) / lik**2
        if speed is not None:  # 목격 속력과 상태가 안 맞으면 감점
            mism = st["stop"] != (speed < p["stop_speed"])
            logw += np.where(mism, math.log(p["speed_lik"]), 0.0)
        if heading is not None:
            hl = math.hypot(p["sigma_head_lik"], sh)
            dh = (st["h"] - heading + 180) % 360 - 180
            if fl > 0:  # 맞는 방향 (1-fl) / 180° 뒤집힌 방향 fl 의 혼합 가능도
                dh2 = (dh + 360) % 360 - 180
                lh = np.log(
                    (1 - fl) * np.exp(-0.5 * (dh / hl) ** 2)
                    + fl * np.exp(-0.5 * (dh2 / hl) ** 2)
                    + 1e-300
                )
            else:
                lh = -0.5 * (dh / hl) ** 2
            logw += lh * (~st["stop"])
        logw *= conf  # 신뢰 낮은 관측은 가능도를 약하게
        w = np.exp(logw - logw.max())
        w /= w.sum()
        idx = r.choice(n, n, p=w)
        new = {k: v[idx].copy() for k, v in st.items()}
        # 관측을 따르는 파티클 (confidence 비율). 나머지는 전파된 위치·방향을 유지 → 틀린 관측에 통째로 끌려가지 않음
        follow = np.ones(n, bool) if conf >= 1.0 else r.random(n) < conf
        ox, oz = self._positions(x, z, n, sp)  # 오차 0 이면 관측값에 고정 (이전과 같음)
        new["x"] = np.where(follow, ox, new["x"])
        new["z"] = np.where(follow, oz, new["z"])
        if heading is not None:
            if fl > 0:  # 살아남은 파티클이 관측과 반대 방향에 가까우면 반대 방향을 유지
                dh = (new["h"] - heading + 180) % 360 - 180
                base = np.where(np.abs(dh) > 90, heading + 180.0, heading)
            else:
                base = np.full(n, float(heading))
            oh = base + r.normal(0, math.hypot(5.0, sh), n)
            new["h"] = np.where(follow, oh, new["h"])
        new["v"] = np.clip(new["v"] + r.normal(0, 0.7, n), 0, 25)
        new["w"] = new["w"] + r.normal(0, 5, n)
        new["go"] = np.clip(new["go"] * np.exp(r.normal(0, 0.2, n)), p["p_go_min"], p["p_go_max"])
        fresh = (r.random(n) < p["fresh_ratio"]) & follow
        f = self._init_particles(x, z, heading, sp, sh, fl)
        for k, v in new.items():
            new[k] = np.where(fresh, f[k], v)
        self.state, self.t = self._apply_speed(new, speed, None if conf >= 1.0 else follow), t

    def predict(self, horizons: list[float]) -> list[dict]:
        if self.state is None:
            return []
        rng = np.random.default_rng(12345)  # 예측은 매번 같은 난수 → 결과 재현
        res, st, prev = {}, self.state, 0.0
        for dt in sorted({float(d) for d in horizons}):
            st = self._propagate(st, dt - prev, rng)
            prev = dt
            pts = np.c_[st["x"], st["z"]]
            x, z, r, cov = _summary(pts)
            res[dt] = {
                "dt": dt,
                "t": self.t + dt,
                "x": x,
                "z": z,
                "radius95": r,
                "cov": [[float(cov[0, 0]), float(cov[0, 1])], [float(cov[1, 0]), float(cov[1, 1])]],
                "samples": pts,
            }
        return [res[float(d)] for d in horizons]
