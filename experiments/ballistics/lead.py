"""리드(요격점) 계산: 움직이는 적을 맞히는 포탑 방위·고각과 발사·착탄 시각.

검토 문서(docs/studio541_modeling_review.md) 2.1절의 순환 관계를 고정점 반복으로 푼다.

    t_발사 = 지연 + 선회시간(지금 포신각 -> 필요 포신각)        (include_slew=False면 지연만)
    조준점 = 적(t_발사 + t_비행)
    (방위, 고각) = aim_at(조준점),  t_비행 = 포구 -> 조준점 수평거리 / (v0 cosθ) + tau
    t_착탄 = t_발사 + t_비행 이 안 바뀔 때까지 반복

반복이 max_iter 안에 수렴하지 않으면 g(t) = T(t) - t 의 부호가 바뀌는 구간을 찾아 이분법으로 푼다.
시각은 모두 '지금'(마지막 관측 시각) 기준 초다. 적 예측은 target(t) -> (x, y, z) 함수로 받는다.
"""

import math
from dataclasses import dataclass

import numpy as np

from experiments.ballistics.ballistics import (
    CONST,
    Constants,
    aim_at,
    barrel_direction,
    hull_rotation,
    reported_elevation,
)

TICK = 0.534  # /get_action 주기 (s, aim_resolution 실측)
YAW_RATE, PITCH_RATE = 40.0, 5.0  # °/s at weight 1 (aim_resolution 실측)
SLEW_OVERHEAD = (
    2 * TICK
)  # 닫힌 루프 조준이 이상 선회시간보다 더 걸린 시간 (aimloop: 0.5–1.5 s, 평균 약 1.1 s)
EL_MIN, EL_MAX = -5.0, 10.0  # 고각 한계, 차체 기준 (°)
AIM_HEIGHT = 0.6  # 적 위치 위 겨냥 높이 (m): 차체 중심 (results.md 검증 판정)
VMAX = 19.6  # 전차 최고 속도 (m/s)


def adiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def slew_time(az_from, el_from, az_to, el_to, overhead=SLEW_OVERHEAD):
    """포신을 옮기는 데 걸리는 시간 (s). 두 축은 동시에 돈다. 이미 맞아 있으면 0"""
    ideal = max(abs(adiff(az_to, az_from)) / YAW_RATE, abs(el_to - el_from) / PITCH_RATE)
    return ideal + overhead if ideal > 1e-6 else 0.0


@dataclass
class Own:
    """아군 상태 (/info). 위치는 playerPos, 포탑은 보고값(playerTurretX, playerTurretY)"""

    pos: tuple
    turret_az: float
    turret_el: float
    hull_yaw: float = 0.0
    hull_pitch: float = 0.0
    hull_roll: float = 0.0
    vel: tuple = (0.0, 0.0, 0.0)

    def at(self, t, c: Constants = CONST):
        """t초 뒤 발사할 때의 아군 위치 (등속, 발사 위치 지연 lag 포함)"""
        v = np.asarray(self.vel, float)
        return np.asarray(self.pos, float) + v * (t + (c.lag if np.any(v) else 0.0))


@dataclass
class Lead:
    az: float | None  # 보고 기준 포탑 방위 (°)
    el: float | None  # 포신 월드 고각 (°)
    t_fire: float  # 발사 시각
    t_flight: float  # 비행 시간 (tau 포함)
    point: np.ndarray | None  # 조준점 (착탄 시각의 적 겨냥점)
    iters: int  # 고정점 반복 횟수
    method: str  # "fixed" | "bisect" | "fail"
    reason: str = ""  # 실패·제약 사유: "range", "el_limit", "no_root"

    @property
    def t_hit(self):
        return self.t_fire + self.t_flight

    @property
    def ok(self):
        return self.method != "fail" and not self.reason


def flight_time(az, el, point, own_pos, own: Own, c: Constants = CONST):
    """보고 포신각 (az, el)로 쏠 때 포구에서 point까지 비행 시간 (tau 포함)"""
    u = barrel_direction(az, el, own.hull_yaw, own.hull_pitch, own.hull_roll)
    pivot = own_pos + hull_rotation(own.hull_yaw, own.hull_pitch, own.hull_roll) @ np.array(
        [c.px, c.h, c.pz]
    )
    m = pivot + c.d * u
    D = float(np.hypot(point[0] - m[0], point[2] - m[2]))
    return D / (c.v0 * float(np.hypot(u[0], u[2]))) + c.tau


def _step(t_hit, own: Own, target, latency, include_slew, c, overhead=SLEW_OVERHEAD):
    """t_hit로 가정한 착탄 시각 -> (새 t_hit, 해). 사정거리 밖이면 None"""
    # 발사 시각은 조준점에 따라 달라지지만 비행 시간이 t_hit - t_fire라서, 먼저 t_fire를 정한 뒤 적 위치를 잡는다
    t_fire = latency
    for _ in range(3):  # 선회시간은 필요각에 달려 있어 한 단계 안에서 몇 번 맞춘다
        p = np.asarray(target(t_hit), float)
        o = own.at(t_fire, c)
        sol = aim_at(p, o, own.hull_yaw, own.hull_pitch, own.hull_roll, c)
        if sol is None:
            return None
        az, el = sol
        t_new = latency + (
            slew_time(own.turret_az, own.turret_el, az, el, overhead) if include_slew else 0.0
        )
        if abs(t_new - t_fire) < 1e-6:
            break
        t_fire = t_new
    tf = flight_time(az, el, p, o, own, c)
    return t_fire + tf, (az, el, t_fire, tf, p)


def _limits_reason(az, el, own: Own):
    lo = reported_elevation(az, EL_MIN, own.hull_yaw, own.hull_pitch, own.hull_roll)
    hi = reported_elevation(az, EL_MAX, own.hull_yaw, own.hull_pitch, own.hull_roll)
    return "" if lo - 1e-6 <= el <= hi + 1e-6 else "el_limit"


def solve_lead(
    own: Own,
    target,
    latency=0.0,
    include_slew=True,
    tol=1e-3,
    max_iter=30,
    t_max=8.0,
    c: Constants = CONST,
    slew_overhead=SLEW_OVERHEAD,
):
    """움직이는 적을 맞히는 사격 해.

    target(t): t초 뒤 적 겨냥점 (x, y, z). latency: 지금부터 가장 빠른 발사까지 (s).
    include_slew: 발사 시각에 포탑 선회시간을 넣음 (처음 겨냥할 때). False면 이미 따라가고 있다고 봄.
    slew_overhead: 선회시간에 더하는 제어 지연 (s). 실측 닫힌 루프는 약 2틱.
    """
    p0 = np.asarray(target(latency), float)
    o0 = own.at(latency, c)
    t_hit = latency + float(np.linalg.norm(p0 - o0)) / c.v0
    last = None
    for k in range(1, max_iter + 1):
        r = _step(t_hit, own, target, latency, include_slew, c, slew_overhead)
        if r is None:
            break
        t_new, last = r
        if abs(t_new - t_hit) < tol:
            az, el, tfi, tfl, p = last
            return Lead(az, el, tfi, tfl, p, k, "fixed", _limits_reason(az, el, own))
        t_hit = t_new
    # 고정점 반복이 안 되면 g(t) = T(t) - t 의 근을 이분법으로
    ts = np.arange(latency + 0.05, t_max, 0.05)
    g_prev, t_prev = None, None
    for t in ts:
        r = _step(t, own, target, latency, include_slew, c, slew_overhead)
        g = None if r is None else r[0] - t
        if g is not None and g_prev is not None and g_prev * g <= 0:
            a, b, ga = t_prev, t, g_prev
            for _ in range(40):
                mid = 0.5 * (a + b)
                rm = _step(mid, own, target, latency, include_slew, c, slew_overhead)
                if rm is None:
                    break
                gm = rm[0] - mid
                if ga * gm <= 0:
                    b = mid
                else:
                    a, ga = mid, gm
                if b - a < tol:
                    break
            rm = _step(0.5 * (a + b), own, target, latency, include_slew, c, slew_overhead)
            if rm is not None:
                az, el, tfi, tfl, p = rm[1]
                return Lead(az, el, tfi, tfl, p, max_iter, "bisect", _limits_reason(az, el, own))
        g_prev, t_prev = g, t
    reason = "range" if last is None else "no_root"
    return Lead(None, None, latency, 0.0, None, max_iter, "fail", reason)


# ---- 적 예측 (target 함수 만들기) ----


def constant_velocity(pos, vel, aim_height=AIM_HEIGHT):
    pos, vel = np.asarray(pos, float), np.asarray(vel, float)
    return lambda t: pos + vel * t + np.array([0.0, aim_height, 0.0])


def hswa(
    pos, speed, heading, yaw_rate=0.0, accel=0.0, reverse=False, aim_height=AIM_HEIGHT, step=0.05
):
    """/info 한 번(+ 직전 한 번)으로 만든 등가속 선회 예측 (predict_motion.py의 hswa와 같음).

    pos: enemyPos, speed: enemySpeed (m/s), heading: enemyBodyX (°), yaw_rate: °/s, accel: m/s².
    """
    pos = np.asarray(pos, float)
    th0 = math.radians(heading) + (math.pi if reverse else 0.0)
    w = math.radians(yaw_rate)

    def f(t):
        n = max(1, math.ceil(t / step))
        dt = t / n
        x, z, th, s = pos[0], pos[2], th0, speed
        for _ in range(n):
            x += s * math.sin(th) * dt
            z += s * math.cos(th) * dt
            th += w * dt
            s = min(VMAX, max(0.0, s + accel * dt))
        return np.array([x, pos[1] + aim_height, z])

    return f


def hswa_from_info(prev, cur, aim_height=AIM_HEIGHT):
    """연속한 /info 두 개(dict: time, enemyPos, enemySpeed, enemyBodyX)로 hswa 예측을 만든다"""
    dt = cur["time"] - prev["time"]
    p1, p0 = cur["enemyPos"], prev["enemyPos"]
    th = math.radians(cur["enemyBodyX"])
    dx, dz = p1["x"] - p0["x"], p1["z"] - p0["z"]
    reverse = dx * math.sin(th) + dz * math.cos(th) < 0
    yaw_rate = adiff(cur["enemyBodyX"], prev["enemyBodyX"]) / dt
    accel = (cur["enemySpeed"] - prev["enemySpeed"]) / dt
    speed = min(
        cur["enemySpeed"], VMAX
    )  # 재시작 직후 첫 /info 속도가 튈 때가 있음 (motion_prediction.md)
    return hswa(
        (p1["x"], p1["y"], p1["z"]), speed, cur["enemyBodyX"], yaw_rate, accel, reverse, aim_height
    )


def predicted_miss(own: Own, target, t_fire=0.0, c: Constants = CONST, t_max=4.0, dt=0.004):
    """지금 포신각(own.turret_az, own.turret_el)으로 t_fire에 쏠 때 포탄이 예측 겨냥점에 가장 가까이 가는 거리 (m)와 그 비행 시간.

    사격 판단에 쓴다: 이 값이 허용 거리(예: 0.5 m) 안이면 쏜다. 고각·방위 허용각을 따로 둘 필요가 없다.
    """
    o = own.at(t_fire, c)
    u = barrel_direction(own.turret_az, own.turret_el, own.hull_yaw, own.hull_pitch, own.hull_roll)
    m = (
        o
        + hull_rotation(own.hull_yaw, own.hull_pitch, own.hull_roll) @ np.array([c.px, c.h, c.pz])
        + c.d * u
    )
    v = c.v0 * u
    best, best_s = float("inf"), None
    for s in np.arange(0.0, t_max, dt):
        p = m + v * s + np.array([0.0, -0.5 * c.g * s * s, 0.0])
        d = float(np.linalg.norm(p - np.asarray(target(t_fire + s + c.tau), float)))
        if d < best:
            best, best_s = d, s
        elif d > best + 5.0:  # 멀어지기 시작함
            break
    return best, best_s


def plan_shot(own: Own, target, tick=TICK, max_ticks=15, overhead=0.0, c: Constants = CONST):
    """앞으로 올 틱 중 포탑이 제때 도착할 수 있는 가장 이른 틱에 쏘는 해. 반환: (k, Lead) 또는 (None, None).

    k번째 틱(지금부터 k·tick 뒤)에 쏜다고 두고 리드를 푼 뒤, 지금 포신각에서 그 해까지 선회시간 + overhead가
    k·tick 안이면 고른다. 발사는 틱에서만 일어나므로 발사 시각을 틱에 맞춰야 한다(빠른 적은 한 틱에 10 m 간다).
    k = 1이면 '다음 틱에 쏠 해를 따라감'과 같다.
    """
    for k in range(1, max_ticks + 1):
        L = solve_lead(own, target, latency=k * tick, include_slew=False, c=c)
        if not L.ok:
            continue
        if slew_time(own.turret_az, own.turret_el, L.az, L.el, overhead) <= k * tick + 1e-9:
            return k, L
    return None, None
