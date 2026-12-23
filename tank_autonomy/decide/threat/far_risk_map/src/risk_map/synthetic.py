"""합성 시나리오 (최초 동작 시험용, 가정 A15). 실제 적 행동·인식 결과가 아니다.

적 진실 경로 - 시작 (80, 77) (시험 서버 원거리 시작점), 적 이동 범위(설정 e18.area) 안 무작위 목표로 직진 11.5 m/s,
  목표 도착 시 30% 확률로 3 s 정지. 직선이 장애물 칸을 지나면 목표를 다시 뽑는다.
적 포탑 - 차체 방위 + 60°·sin(2πt/10) (시험 서버의 ±60° 10 s 왕복과 같은 모양).
관측(E01·E07) - 처음 2 s는 미탐지, 이후 12 s 주기로 6 s 보임 / 6 s 안 보임. 위치 잡음 σ 1.5 m, 방위 잡음 σ 2°.
E18 - 이 파일의 간이 파티클 생성기(SimpleParticles)로 만든다. 예측팀 파티클 필터는 쓰지 않는다
  (프로젝트 규칙: 팀원 인계 자료 모듈을 import하지 않음, tests/test_v10_residual). 형식은 E18 명세(dt 1~10 s, cov, radius95)
  + 요청 형식 cells(2 m 칸별 파티클 수).
아군 - (200, 40)에서 북쪽으로 3 m/s, z 260에서 되돌아옴 (모래시계 기존 판정에만 쓰임).
"""
from __future__ import annotations

import math

import numpy as np

from .config import load
from .e18 import cells_from_particles


def default_area() -> tuple:
    return tuple(float(v) for v in load()["e18"]["area"])


class SimpleParticles:
    """합성 E18용 간이 파티클 예측 (예측팀 모델의 대용이 아니라 시험 입력 생성기).
    관측 때 파티클을 관측 위치 주변으로 다시 뿌리고(방향 N(h, 15°), 속력 N(v, 2), 정지 확률), 예측 때 굴린다:
    회전 속도 무작위(σ 10°/s), 이동 범위 밖으로 나가지 않음. 가중치는 모두 같다."""

    def __init__(self, area: tuple, n: int = 600, seed: int = 0):
        self.area, self.n, self.seed = area, n, seed
        self.rng = np.random.default_rng(seed)
        self.state = None
        self.t = None

    def update(self, t, x, z, heading, speed, sigma_pos):
        r, n = self.rng, self.n
        moving = speed > 0.5
        v = np.where(r.random(n) < (0.85 if moving else 0.3), np.clip(r.normal(11.5, 2.0, n), 0, 20), 0.0)
        self.state = {"x": x + r.normal(0, sigma_pos, n), "z": z + r.normal(0, sigma_pos, n),
                      "h": heading + r.normal(0, 15.0, n), "v": v}
        self.t = t

    def predict(self, horizons):
        if self.state is None:
            return []
        r = np.random.default_rng(self.seed + 12345)
        st = {k: v.copy() for k, v in self.state.items()}
        a = self.area
        out, now, step = [], 0.0, 0.25
        for hz in sorted(horizons):
            while now < hz - 1e-9:
                dt = min(step, hz - now)
                st["h"] += r.normal(0, 10.0, self.n) * math.sqrt(dt)
                hr = np.radians(st["h"])
                st["x"] = np.clip(st["x"] + st["v"] * np.sin(hr) * dt, a[0], a[1])
                st["z"] = np.clip(st["z"] + st["v"] * np.cos(hr) * dt, a[2], a[3])
                now += dt
            pts = np.c_[st["x"], st["z"]]
            mu = pts.mean(0)
            out.append({"x": float(mu[0]), "z": float(mu[1]), "cov": np.cov(pts.T),
                        "radius95": float(np.quantile(np.hypot(*(pts - mu).T), 0.95)), "samples": pts.copy()})
        return out


class SyntheticScenario:
    def __init__(self, occupied: np.ndarray, seed: int = 7, duration_s: float = 90.0, step_s: float = 0.5,
                 sigma_pos: float = 1.5, sigma_muzzle: float = 2.0, with_cells: bool = True, area=None):
        self.occ = occupied
        self.rng = np.random.default_rng(seed)
        self.step = step_s
        self.n = int(round(duration_s / step_s)) + 1
        self.sigma_pos, self.sigma_muzzle = sigma_pos, sigma_muzzle
        self.with_cells = with_cells
        self.area = default_area() if area is None else tuple(area)
        self.truth = self._truth()
        self.pf = SimpleParticles(self.area, seed=seed)
        self.first_obs_t = None
        self.last_obs_t = None

    def _free_line(self, a, b) -> bool:
        n = int(math.hypot(b[0] - a[0], b[1] - a[1])) + 1
        for s in np.linspace(0.0, 1.0, n + 1):
            x, z = a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s
            if self.occ[int(z), int(x)]:
                return False
        return True

    def _truth(self) -> list:
        pos, hdg, v = np.array([80.0, 77.0]), 180.0, 11.5
        goal, stop_until = None, -1.0
        out = []
        for i in range(self.n):
            t = i * self.step
            if goal is None:
                for _ in range(200):
                    g = np.array([self.rng.uniform(self.area[0] + 10, self.area[1] - 10), self.rng.uniform(self.area[2] + 10, self.area[3] - 10)])
                    if not self.occ[int(g[1]), int(g[0])] and self._free_line(pos, g) and np.hypot(*(g - pos)) > 30:
                        goal = g
                        break
            speed = 0.0
            if t >= stop_until and goal is not None:
                d = goal - pos
                dist = float(np.hypot(*d))
                hdg = math.degrees(math.atan2(d[0], d[1])) % 360.0
                stepd = v * self.step
                if dist <= stepd:
                    pos = goal.copy()
                    goal = None
                    if self.rng.random() < 0.3:
                        stop_until = t + 3.0
                else:
                    nxt = pos + d / dist * stepd
                    if self.occ[int(nxt[1]), int(nxt[0])]:      # 직선 점검(1 m 간격) 사이로 모서리를 스치면 목표를 다시 뽑음
                        goal = None
                    else:
                        pos, speed = nxt, v
            muzzle = (hdg + 60.0 * math.sin(2 * math.pi * t / 10.0)) % 360.0
            out.append({"t": t, "x": float(pos[0]), "z": float(pos[1]), "heading": hdg, "speed": speed, "muzzle": muzzle})
        return out

    @staticmethod
    def seen(t: float) -> bool:
        return t >= 2.0 and ((t - 2.0) % 12.0) < 6.0

    def own(self, t: float) -> tuple:
        span = 220.0                                   # z 40 ↔ 260 왕복
        s = (3.0 * t) % (2 * span)
        return 200.0, float(40.0 + (s if s <= span else 2 * span - s))

    def step_at(self, i: int, episode_id: str = "syn-0001") -> dict:
        """프레임 i → {t, truth, obs(E01·E07 또는 None), e18, own}."""
        tr = self.truth[i]
        t = tr["t"]
        obs = None
        if self.seen(t):
            ox = tr["x"] + self.rng.normal(0, self.sigma_pos)
            oz = tr["z"] + self.rng.normal(0, self.sigma_pos)
            obs = {"t": t, "x": ox, "z": oz, "muzzle_az": (tr["muzzle"] + self.rng.normal(0, self.sigma_muzzle)) % 360.0,
                   "muzzle_sigma": self.sigma_muzzle, "heading": tr["heading"], "speed": tr["speed"]}
            self.pf.update(t, ox, oz, tr["heading"], tr["speed"], self.sigma_pos)
            self.first_obs_t = t if self.first_obs_t is None else self.first_obs_t
            self.last_obs_t = t
        e18 = {"feature": "E18", "schema": "enemy_track/1", "source": "synthetic", "model": "particle",
               "t_gen": t, "episode_id": episode_id, "t_last": self.last_obs_t, "horizon_s": 10.0, "step_s": 1.0,
               "points": None, "status": "NO_TRACK"}
        if self.last_obs_t is not None:
            age = t - self.last_obs_t
            if age > 30.0:
                e18["status"] = "LOST"
            else:
                e18["status"] = "OK"
                preds = self.pf.predict([age + d for d in range(1, 11)])
                pts = []
                for d, p in zip(range(1, 11), preds):
                    c = np.asarray(p["cov"], float)
                    pt = {"dt": float(d), "t": t + d, "x": p["x"], "z": p["z"], "cov": [c[0, 0], c[0, 1], c[1, 1]],
                          "radius95": p["radius95"]}
                    if self.with_cells:
                        pt["cells"] = cells_from_particles(p["samples"], 2.0)
                    pts.append(pt)
                e18["points"] = pts
        return {"t": t, "truth": tr, "obs": obs, "e18": e18, "own": self.own(t)}
