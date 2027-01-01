"""포탄 궤도식: 포신 각도·아군 상태 -> 궤적, 착탄점, 체공시간. 상수는 results.md 참고.

좌표: 월드 x·z 수평, y 위 (m). 방위 az: 0° = +z, 시계방향 (+x 쪽이 90°). 고각 el: 위가 +.
포신 각도는 /info의 playerTurretX·playerTurretY다. 둘은 서로 다른 물체의 월드 오일러다(E4):
  playerTurretX = 포탑 몸체의 월드 방위 (포탑은 차체와 함께 기울어 있음)
  playerTurretY = 포신의 월드 고각
  평지에서는 그대로 포신 방위·고각이지만, 차체가 기울면 포신의 실제 방위가 playerTurretX와 최대 2°쯤 다르다.
  barrel_direction()이 이 변환을 한다.
  포구   = 아군 위치 + 아군 속도·lag + R차체 · (px, h, pz) + d · u      (u = 포신 방향 단위벡터)
  초속   = v0 · u + alpha · 아군 속도
  가속도 = (0, -g, 0) - 저항 (저항 없음 채택. linear/quad는 비교용)
  R차체  = Ry(yaw) · Rx(pitch) · Rz(roll)   (playerBodyX, playerBodyY, playerBodyZ; Unity 오일러)
  체공시간 = 비행 시간 + tau (사격 응답 -> 탄착 보고, 벽시계)
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Constants:
    v0: float = 56.214  # 포구 초속 (m/s)
    g: float = 9.81  # 중력 (m/s²)
    h: float = 2.147  # 포탑 회전축 높이 (아군 위치 기준, m)
    d: float = 4.250  # 회전축 -> 포구 거리 (m)
    px: float = 0.024  # 회전축의 차체 기준 오른쪽 오프셋 (m)
    pz: float = 0.354  # 회전축의 차체 기준 앞쪽 오프셋 (m)
    tau: float = 0.010  # 체공시간에 더하는 지연 (s)
    lag: float = 0.038  # 주행 중: /get_action 위치에서 이만큼 (s) 더 간 자리에서 발사됨 (E3)
    alpha: float = 0.0  # 아군 속도 상속 비율 (E3: 상속 안 함)
    k: float = 0.0  # 저항 계수 (비교용)
    drag: str = "none"


CONST = Constants()


def direction(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    return np.array([np.sin(az) * np.cos(el), np.sin(el), np.cos(az) * np.cos(el)])


def hull_rotation(yaw, pitch=0.0, roll=0.0):
    y, p, r = np.radians([yaw, pitch, roll])
    Ry = np.array([[np.cos(y), 0, np.sin(y)], [0, 1, 0], [-np.sin(y), 0, np.cos(y)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    Rz = np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])
    return Ry @ Rx @ Rz


def _azimuth(f):
    return float(np.degrees(np.arctan2(f[0], f[2])))


def turret_frame(turret_az, hull_yaw=0.0, hull_pitch=0.0, hull_roll=0.0):
    """playerTurretX(포탑 몸체의 월드 방위)를 만족하는 포탑의 월드 회전 T = R차체 · Ry(차체 기준 포탑 방위)"""
    H = hull_rotation(hull_yaw, hull_pitch, hull_roll)
    ly = turret_az - hull_yaw
    for _ in range(20):  # 방위 오차의 기울기가 거의 1이라 몇 번이면 수렴
        f = H @ np.array([np.sin(np.radians(ly)), 0.0, np.cos(np.radians(ly))])
        e = (_azimuth(f) - turret_az + 180.0) % 360.0 - 180.0
        ly -= e
        if abs(e) < 1e-9:
            break
    return H @ hull_rotation(ly)


def barrel_direction(turret_az, barrel_el, hull_yaw=0.0, hull_pitch=0.0, hull_roll=0.0):
    """보고된 (playerTurretX, playerTurretY)와 차체 자세 -> 포신 방향 단위벡터 (월드)"""
    T = turret_frame(turret_az, hull_yaw, hull_pitch, hull_roll)
    fz, fy = T[:, 2], T[:, 1]  # 포탑의 앞, 위 (포신은 이 평면에서 고각 le만큼 들림)
    r = np.hypot(fz[1], fy[1])
    phi = np.arctan2(fz[1], fy[1])
    le = np.arcsin(np.clip(np.sin(np.radians(barrel_el)) / r, -1, 1)) - phi
    return np.cos(le) * fz + np.sin(le) * fy


def reported_elevation(turret_az, local_el, hull_yaw=0.0, hull_pitch=0.0, hull_roll=0.0):
    """포탑 방위 turret_az에서 차체 기준 고각 local_el일 때 보고될 playerTurretY (고각 한계 -5~+10°가 차체 기준)"""
    T = turret_frame(turret_az, hull_yaw, hull_pitch, hull_roll)
    f = np.cos(np.radians(local_el)) * T[:, 2] + np.sin(np.radians(local_el)) * T[:, 1]
    return float(np.degrees(np.arcsin(f[1])))


@dataclass
class Shot:
    points: np.ndarray  # (n, 4): t, x, y, z  (t는 발사 기준)
    impact: np.ndarray | None  # (x, y, z)
    flight_time: float | None  # 사격 응답 -> 탄착 보고 (tau 포함)
    muzzle: np.ndarray = field(default_factory=lambda: np.zeros(3))


def _accel(v, c):
    a = np.array([0.0, -c.g, 0.0])
    if c.drag == "linear":
        a = a - c.k * v
    elif c.drag == "quad":
        a = a - c.k * np.linalg.norm(v) * v
    return a


def trajectory(
    az_deg,
    el_deg,
    own_pos,
    own_vel=(0.0, 0.0, 0.0),
    hull_yaw=0.0,
    hull_pitch=0.0,
    hull_roll=0.0,
    ground_y=None,
    c: Constants = CONST,
    dt=0.002,
    t_max=20.0,
):
    """az_deg, el_deg: 보고된 playerTurretX, playerTurretY. ground_y: 착탄면 높이 (수 하나 또는 ground_y(x, z)). None이면 아군 위치 높이 - 0.13 (평지에서 잰 값).

    착탄은 내려오는 중에 착탄면을 지나는 점. 언덕에 올라가는 중에 맞는 경우는 ground_y 함수로 지형을 줘야 한다(RK4 경로).
    """
    own_pos, own_vel = np.asarray(own_pos, float), np.asarray(own_vel, float)
    u = barrel_direction(az_deg, el_deg, hull_yaw, hull_pitch, hull_roll)
    pivot = hull_rotation(hull_yaw, hull_pitch, hull_roll) @ np.array([c.px, c.h, c.pz])
    p = own_pos + own_vel * c.lag + pivot + c.d * u
    v = c.v0 * u + c.alpha * own_vel
    if ground_y is None:
        ground_y = own_pos[1] - 0.13
    gy = ground_y if callable(ground_y) else (lambda x, z, y0=ground_y: y0)
    muzzle, pts, t = p.copy(), [(0.0, *p)], 0.0
    if c.drag == "none" and not callable(ground_y):  # 해석해
        disc = v[1] ** 2 + 2 * c.g * (p[1] - ground_y)
        if disc < 0:
            return Shot(np.array(pts), None, None, muzzle)
        tf = (v[1] + np.sqrt(disc)) / c.g
        ts = np.linspace(0, tf, 50)
        P = p + np.outer(ts, v) + np.outer(0.5 * ts**2, [0, -c.g, 0])
        return Shot(np.column_stack([ts, P]), P[-1], tf + c.tau, muzzle)
    while t < t_max:  # RK4 (저항이 있거나 지형이 함수일 때)
        k1v, k1p = _accel(v, c), v
        k2v, k2p = _accel(v + 0.5 * dt * k1v, c), v + 0.5 * dt * k1v
        k3v, k3p = _accel(v + 0.5 * dt * k2v, c), v + 0.5 * dt * k2v
        k4v, k4p = _accel(v + dt * k3v, c), v + dt * k3v
        pn = p + dt / 6 * (k1p + 2 * k2p + 2 * k3p + k4p)
        vn = v + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        if pn[1] <= gy(pn[0], pn[2]):
            f = (p[1] - gy(p[0], p[2])) / max(p[1] - pn[1], 1e-12)
            hit = p + f * (pn - p)
            pts.append((t + f * dt, *hit))
            return Shot(np.array(pts), hit, t + f * dt + c.tau, muzzle)
        p, v, t = pn, vn, t + dt
        pts.append((t, *p))
    return Shot(np.array(pts), None, None, muzzle)


def aim_at(point, own_pos, hull_yaw=0.0, hull_pitch=0.0, hull_roll=0.0, c: Constants = CONST):
    """점 point를 지나게 쏘는 (보고 기준) 포탑 방위, 포신 고각. 정지 사격, 낮은 탄도. 못 닿으면 None"""
    point, own_pos = np.asarray(point, float), np.asarray(own_pos, float)
    pivot = own_pos + hull_rotation(hull_yaw, hull_pitch, hull_roll) @ np.array([c.px, c.h, c.pz])
    az_t, el_t = _azimuth(point - pivot), 0.0
    for _ in range(8):  # 포구 위치가 각도에 따라 달라서 몇 번 되풀이
        m = pivot + c.d * direction(az_t, el_t)
        dxz = point[[0, 2]] - m[[0, 2]]
        D, dy = float(np.hypot(*dxz)), float(point[1] - m[1])
        az_t = float(np.degrees(np.arctan2(dxz[0], dxz[1])))
        # dy = D tanθ - g D² / (2 v0² cos²θ)  ->  tanθ에 대한 2차식 (낮은 근)
        a = c.g * D**2 / (2 * c.v0**2)
        disc = D**2 - 4 * a * (a + dy)
        if disc < 0:
            return None
        el_t = float(np.degrees(np.arctan((D - np.sqrt(disc)) / (2 * a))))
    az_r = az_t
    for _ in range(20):  # 보고 방위(포탑 몸체)와 포신 실제 방위의 차이를 되풀이로 맞춤
        e = (
            _azimuth(barrel_direction(az_r, el_t, hull_yaw, hull_pitch, hull_roll)) - az_t + 180.0
        ) % 360.0 - 180.0
        az_r -= e
        if abs(e) < 1e-9:
            break
    return az_r % 360.0, el_t
