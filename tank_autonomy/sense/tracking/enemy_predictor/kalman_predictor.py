"""
적 전차 경로 예측 - 감쇠속도 칼만 필터 (Damped-Velocity KF). tank_v2 와 같고 map_bounds 만 새 범위

v1(등속 KF)과의 차이: DEFAULTS 의 tau_v, sigma_v 만 다름 (코드는 같음)
  - 20분 수집 데이터에서 10초 뒤 평균 오차 v1 86m → v2 약 65m (정지 가정 69m)
  - v1 은 tau_v=None 으로 두면 그대로 재현됨 (kalman_predictor_v1.py 에 보관)

입력 (관측 1회)
  t        : 목격 시각 (초, 시뮬레이터 /info 의 "time")
  x, z     : 적 위치 (지면 평면. 시뮬레이터는 y 가 높이이므로 평면 좌표는 x, z)
  heading  : 차체 방향 (도). 0° = +z 방향, 시계방향(+x 쪽)이 +  (/info 의 "enemyBodyX")
  speed    : (선택) 적 속력. 인식팀 작업 후에는 없을 수 있으므로 기본은 사용 안 함

출력
  미래 시각 t 별 예측 위치 (x, z) + 2x2 공분산 + 95% 오차 반경

상태  s = [x, z, vx, vz]   (등속 모델, 가속도는 백색잡음으로 취급)
      tau_v 를 주면 감쇠속도 모델 (예측할수록 속도가 줄어드는 등속 변형, 비교용)

관측 모델
  1) 위치      : (x, z)                     → 선형 칼만 갱신
  2) 차체 방향 : atan2(vx, vz) = heading    → 확장 칼만(EKF) 갱신
     - 관측 간격이 10초로 길어서 위치 두 개로 구한 속도는 방향이 부정확함.
       차체 방향은 "지금 어느 쪽으로 가고 있는지"를 바로 알려주므로 방향 추정에 사용
     - 첫 관측에서는 속도를 차체 방향으로 초기화 (속력은 V0 로 가정, 크기 불확실성 크게)
  3) 속력(선택): speed 가 주어지면 v = speed·(sin h, cos h) 를 속도 관측으로 사용

사용 예
    from kalman_predictor import EnemyKF
    kf = EnemyKF()
    kf.update(t=10.2, x=120.5, z=80.1, heading=45.0)
    kf.update(t=20.1, x=150.3, z=101.7, heading=60.0)
    for p in kf.predict([2, 5, 10, 20]):
        print(p["t"], p["x"], p["z"], p["radius95"])
"""

from __future__ import annotations

import math

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.area import AREA

CHI2_95_2D = 5.991  # 자유도 2 카이제곱 95% → 95% 오차 타원
DEFAULTS = {
    "sigma_a": 3.0,  # 가속도 잡음 표준편차 (m/s²). 클수록 회전·정지를 크게 의심 → 반경 커짐
    "tau_v": 5.0,  # 감쇠속도 시간상수 (초). None = 순수 등속(v1).
    # 값을 주면 예측 속도가 exp(-dt/tau) 로 줄어듦 → 먼 미래는 "멈춘다/방향 바꾼다" 쪽으로
    # (적이 10~20초마다 방향을 바꾸면 등속보다 오차가 작아질 수 있음)
    "sigma_v": 6.5,  # tau_v 사용 시 적 속도의 표준편차 (m/s)
    "sigma_pos": 0.5,  # 위치 관측 오차 (m). 서버 정답값이면 작게, 인식팀 결과면 거리 오차만큼
    "sigma_heading": 5.0,  # 차체 방향 관측 오차 (도)
    "sigma_speed": 1.0,  # 속력 관측 오차 (m/s) - use_speed 일 때만
    "v0": 11.5,  # 첫 관측 때 가정하는 속력 (m/s)
    "sigma_v0_along": 2.0,  # 첫 관측 속력 불확실성 (진행 방향, m/s)
    "sigma_v0_cross": 1.0,  # 첫 관측 속도 불확실성 (옆 방향, m/s)
    "v_max": 20.0,  # 이보다 빠르게 추정되면 잘라냄 (m/s)
    "heading_min_speed": 0.5,  # 추정 속력이 이보다 작으면 방향 관측을 건너뜀 (정지 중엔 방향 정보가 무의미)
    "use_heading": True,
    "use_speed": False,
    "map_bounds": AREA,  # (x_min, x_max, z_min, z_max) = 적 이동 범위 (area.py). 예측 중심을 범위 안으로 자름
}


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def heading_vec(heading_deg):
    """차체 방향(도) → 단위 벡터 (dx, dz). 0° = +z, 90° = +x."""
    h = math.radians(heading_deg)
    return math.sin(h), math.cos(h)


class EnemyKF:
    def __init__(self, **params: object) -> None:
        self.p = dict(DEFAULTS)
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"모르는 설정: {unknown}")
        self.p.update(params)
        self.reset()

    # ------------------------------------------------------------------ 기본
    def reset(self) -> None:
        self.s = None  # [x, z, vx, vz]
        self.P = None
        self.t = None
        self.n_updates = 0

    @property
    def initialized(self):
        return self.s is not None

    def _F_Q(self, dt):
        F = np.eye(4)
        tau = self.p["tau_v"]
        if tau:
            # 감쇠속도(적분 OU) 모델: v 가 0 으로 되돌아가려는 성질
            e = math.exp(-dt / tau)
            F[0, 2] = F[1, 3] = tau * (1 - e)
            F[2, 2] = F[3, 3] = e
            s2 = self.p["sigma_v"] ** 2
            Q1 = s2 * np.array(
                [
                    [tau**2 * (2 * dt / tau - 3 + 4 * e - e * e), tau * (1 - e) ** 2],
                    [tau * (1 - e) ** 2, 1 - e * e],
                ]
            )
        else:
            F[0, 2] = F[1, 3] = dt
            q = self.p["sigma_a"] ** 2
            # 연속 백색잡음 가속도(CWNA) 이산화
            Q1 = np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]]) * q
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = Q1
        Q[np.ix_([1, 3], [1, 3])] = Q1
        return F, Q

    def _propagate(self, s, P, dt):
        if dt <= 0:
            return s.copy(), P.copy()
        F, Q = self._F_Q(dt)
        return F @ s, F @ P @ F.T + Q

    def _kalman(self, z, h, H, R, angle=False):
        y = z - h
        if angle:
            y = np.array([wrap_pi(float(y[0]))])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ y
        I_KH = np.eye(4) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form (수치 안정)

    def _clamp_speed(self):
        v = math.hypot(self.s[2], self.s[3])
        if v > self.p["v_max"]:
            self.s[2:] *= self.p["v_max"] / v

    # ------------------------------------------------------------------ 관측
    def _init(self, t, x, z, heading, speed, sigma_pos=None):
        p = self.p
        sp = p["sigma_pos"] if sigma_pos is None else sigma_pos
        self.t = t
        if heading is not None and p["use_heading"]:
            ux, uz = heading_vec(heading)
            v0 = speed if (speed is not None and p["use_speed"]) else p["v0"]
            sa = p["sigma_speed"] if (speed is not None and p["use_speed"]) else p["sigma_v0_along"]
            sc = p["sigma_v0_cross"]
            Rm = np.array([[ux, uz], [uz, -ux]]).T  # 열: 진행 방향, 옆 방향
            Pv = Rm @ np.diag([sa**2, sc**2]) @ Rm.T
            self.s = np.array([x, z, v0 * ux, v0 * uz], dtype=float)
        else:
            Pv = np.eye(2) * (p["v0"] ** 2 + p["sigma_v0_along"] ** 2)
            self.s = np.array([x, z, 0.0, 0.0], dtype=float)
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = np.eye(2) * sp**2
        self.P[2:, 2:] = Pv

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
        """목격 1회 반영. t 는 초 단위 목격 시각.

        관측마다 인식 오차를 따로 줄 수 있음 (안 주면 DEFAULTS). 이번 관측에만 쓰고 저장하지 않음.
          sigma_pos (m), sigma_heading (°)  : 관측 잡음 R
          confidence (0~1)                  : 낮을수록 R 을 1/confidence 배로 키움 (표준편차는 1/√confidence 배)
          heading_flip (0~1)                : 방향이 180° 뒤집혀 올 확률. 0보다 크면 관측 방향과 그 반대 중
                                              지금 추정 속도 방향에 가까운 쪽을 씀
        """
        p = self.p
        k = 1.0 / math.sqrt(max(float(confidence), 1e-3)) if confidence is not None else 1.0
        sp = (p["sigma_pos"] if sigma_pos is None else max(float(sigma_pos), 0.1)) * k
        sh = (p["sigma_heading"] if sigma_heading is None else max(float(sigma_heading), 0.5)) * k
        fl = 0.0 if heading_flip is None else float(heading_flip)
        if heading is not None and fl > 0 and self.s is not None:
            vx, vz = self.s[2], self.s[3]
            if vx * vx + vz * vz > p["heading_min_speed"] ** 2:
                d = (heading - math.degrees(math.atan2(vx, vz)) + 180) % 360 - 180
                if abs(d) > 90:
                    heading = (heading + 180.0) % 360.0
        if self.s is None:
            self._init(t, x, z, heading, speed, sp)
            self.n_updates = 1
            return
        if t < self.t - 1e-6:  # 시간이 거꾸로 가면 (맵 재시작) 처음부터
            self.reset()
            self._init(t, x, z, heading, speed, sp)
            self.n_updates = 1
            return
        self.s, self.P = self._propagate(self.s, self.P, t - self.t)
        self.t = t

        # 1) 위치
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        self._kalman(np.array([x, z]), self.s[:2], H, np.eye(2) * sp**2)

        # 3) 속력 (선택): 속도 벡터 관측
        if speed is not None and p["use_speed"] and heading is not None:
            ux, uz = heading_vec(heading)
            Hv = np.zeros((2, 4))
            Hv[0, 2] = Hv[1, 3] = 1.0
            shv = math.radians(sh) * max(speed, 0.0)
            Rm = np.array([[ux, uz], [uz, -ux]]).T
            Rv = Rm @ np.diag([p["sigma_speed"] ** 2, shv**2 + 1e-4]) @ Rm.T
            self._kalman(np.array([speed * ux, speed * uz]), self.s[2:], Hv, Rv)
        # 2) 차체 방향 (EKF)
        elif heading is not None and p["use_heading"]:
            vx, vz = self.s[2], self.s[3]
            v2 = vx * vx + vz * vz
            if v2 > p["heading_min_speed"] ** 2:
                Hh = np.zeros((1, 4))
                Hh[0, 2] = vz / v2
                Hh[0, 3] = -vx / v2
                Rh = np.array([[math.radians(sh) ** 2]])
                self._kalman(
                    np.array([math.radians(heading)]),
                    np.array([math.atan2(vx, vz)]),
                    Hh,
                    Rh,
                    angle=True,
                )
        self._clamp_speed()
        self.n_updates += 1

    # ------------------------------------------------------------------ 예측
    def predict(self, horizons: list[float]) -> list[dict]:
        """마지막 목격 시각 기준 horizons 초 뒤의 예측 목록.

        반환: [{"dt", "t", "x", "z", "cov": [[xx, xz], [xz, zz]], "radius95", "sigma_major"}, ...]
        radius95 = 95% 오차 타원의 장축 반경 (원으로 보수적으로 근사, A* 비용 등에 바로 사용 가능)
        """
        if self.s is None:
            return []
        out = []
        b = self.p["map_bounds"]
        for dt in horizons:
            s, P = self._propagate(self.s, self.P, float(dt))
            x, z = float(s[0]), float(s[1])
            if b is not None:
                x = min(max(x, b[0]), b[1])
                z = min(max(z, b[2]), b[3])
            C = P[:2, :2]
            lam = float(np.linalg.eigvalsh(C).max())
            out.append(
                {
                    "dt": float(dt),
                    "t": self.t + float(dt),
                    "x": x,
                    "z": z,
                    "cov": [[float(C[0, 0]), float(C[0, 1])], [float(C[1, 0]), float(C[1, 1])]],
                    "radius95": math.sqrt(CHI2_95_2D * lam),
                    "sigma_major": math.sqrt(lam),
                }
            )
        return out

    def velocity(self) -> tuple[float, float] | None:
        return None if self.s is None else (float(self.s[2]), float(self.s[3]))


def predict_from_observations(observations, horizons, **params):
    """관측 목록 [(t, x, z, heading[, speed]), ...] 으로 마지막 시각 이후를 예측 (API 용 편의 함수)."""
    kf = EnemyKF(**params)
    for o in sorted(observations, key=lambda o: o[0]):
        kf.update(o[0], o[1], o[2], o[3] if len(o) > 3 else None, o[4] if len(o) > 4 else None)
    return kf.predict(horizons)
