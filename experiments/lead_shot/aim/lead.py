# ============================================================
# aim/lead.py  (예측 조준: 움직이는 적의 t초 뒤 자리를 겨눔)
#  - t = 포탄 체공시간 + latency (발사 지연). 쏘는 순간부터 잼
#      자리가 바뀌면 t 도 바뀌므로 t 가 멈출 때까지 반복
#  - 가정: 적은 t 동안 등속 직진, 우리는 멈춰 있음
#  - 포탄 모델: aim.ballistics.load() (실측)
#  - 방위: 0° = +z, 시계 방향. 속도는 (vx, vz) m/s
#  - 쓰는 법: 매 틱 solve() 를 다시 부르고 turret_cmd() 로 돌리다가 ready() 면 발사
#  - 단독 실행: python -m aim.lead  (가상 사격 확인)
# ============================================================
import math
from dataclasses import dataclass

from aim import ballistics

TARGET_H = 1.2                       # 적 발밑에서 겨눌 높이 (m)
PITCH_MIN, PITCH_MAX = -5.0, 10.0    # 포신 한계 (평지, °)
YAW_RATE, UP_RATE, DOWN_RATE = 40.0, 6.0, 3.5     # 포탑 속도 실측 (°/s)


@dataclass
class Lead:
    yaw: float        # 겨눌 방위 (°)
    pitch: float      # 겨눌 포신 각 (°, 땅 기준)
    t: float          # 체공시간 (초)
    dist: float       # 예측 지점까지 수평 거리 (m)
    x: float          # 예측 지점
    z: float


def adiff(a, b):
    return (a - b + 180) % 360 - 180


def vel_from_heading(body_deg, speed):
    """차체 방향과 속도 -> (vx, vz). 후진이면 speed 를 음수로"""
    h = math.radians(body_deg)
    return speed * math.sin(h), speed * math.cos(h)


def vel_from_track(track):
    """[(시뮬레이션 시각, x, z), ...] -> (vx, vz). 후진도 저절로 맞음. 0.3 ~ 0.6초 치를 넣는 것을 권함"""
    if len(track) < 2 or track[-1][0] <= track[0][0]:
        return 0.0, 0.0
    (t0, x0, z0), (t1, x1, z1) = track[0], track[-1]
    return (x1 - x0) / (t1 - t0), (z1 - z0) / (t1 - t0)


def solve(shell, me, enemy, vel, latency=0.0, T=None, limits=(PITCH_MIN, PITCH_MAX)):
    """me, enemy = (x, 땅 높이, z). T(지형)를 주면 예측 지점의 땅 높이와 경사에 따른 포신 한계도 씀
       -> Lead, 못 닿거나 포신이 안 가면 None"""
    t = 0.0
    for _ in range(50):
        px = enemy[0] + vel[0] * (t + latency)
        pz = enemy[2] + vel[1] * (t + latency)
        ground = T.height(px, pz) if T is not None else enemy[1]
        dx, dz = px - me[0], pz - me[2]
        d = math.hypot(dx, dz)
        pitch = shell.need_pitch(d, ground + TARGET_H - me[1] - shell.muzzle_h)
        if pitch is None:
            return None
        new = shell.flight_time(d, pitch)
        if abs(new - t) < 1e-3:
            yaw = math.degrees(math.atan2(dx, dz)) % 360
            lo, hi = T.pitch_limits(me[0], me[2], yaw) if T is not None else limits
            return Lead(yaw, pitch, new, d, px, pz) if lo <= pitch <= hi else None
        t = new
    return None


def ready(lead, yaw, pitch, half_w=1.0, half_h=0.5):
    """지금 포신으로 쏘면 예측 지점에서 좌우 half_w, 위아래 half_h (m) 안인가 (위아래는 근사)"""
    if lead is None:
        return False
    side = lead.dist * math.tan(math.radians(min(89.0, abs(adiff(lead.yaw, yaw)))))
    up = lead.dist * abs(math.tan(math.radians(lead.pitch)) - math.tan(math.radians(pitch)))
    return side <= half_w and up <= half_h


def turret_cmd(lead, yaw, pitch, tick):
    """-> /get_action 의 turretQE, turretRF. tick = 명령 간격 (초)"""
    ey, ep = adiff(lead.yaw, yaw), lead.pitch - pitch
    qe = min(1.0, abs(ey) / (YAW_RATE * tick))
    rf = min(1.0, abs(ep) / ((UP_RATE if ep > 0 else DOWN_RATE) * tick))
    return {"turretQE": {"command": "E" if ey > 0 else "Q", "weight": round(qe, 3)},
            "turretRF": {"command": "R" if ep > 0 else "F", "weight": round(rf, 3)}}


if __name__ == "__main__":
    sh, me = ballistics.load(), (0.0, 0.0, 0.0)
    print(f"[포탄] {sh.v:.1f} m/s")
    for name, en, body, spd in (("정지", (0, 0, 80), 0, 0), ("옆으로", (0, 0, 80), 90, 10), ("접근", (0, 0, 100), 180, 10),
                                ("멀어짐", (0, 0, 80), 0, 10), ("대각선", (30, 0, 70), 225, 10), ("후진", (0, 0, 80), 90, -5),
                                ("사거리 밖", (0, 0, 150), 90, 10)):
        v = vel_from_heading(body, spd)
        a = solve(sh, me, en, v)
        if a is None:
            print(f"  {name}: 쏠 수 없음")
            continue
        # 확인: 포탄과 적을 따로 0.1 ms 씩 움직여 가장 가까워진 거리
        th, y = math.radians(a.pitch), math.radians(a.yaw)
        miss = 1e9
        for i in range(int((a.t + 0.5) * 10000)):
            s = i / 10000
            r = sh.v * math.cos(th) * s
            b = (r * math.sin(y), sh.muzzle_h + sh.v * math.sin(th) * s - sh.g * s * s / 2, r * math.cos(y))
            miss = min(miss, math.dist(b, (en[0] + v[0] * s, en[1] + TARGET_H, en[2] + v[1] * s)))
        print(f"  {name}: 방위 {a.yaw:.1f}° 포신 {a.pitch:+.1f}° 체공 {a.t:.2f}초 거리 {a.dist:.1f} m -> 빗나감 {miss:.3f} m")
