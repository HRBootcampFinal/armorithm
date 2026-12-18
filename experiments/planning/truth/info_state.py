# ============================================================
# 셀24: experiments/planning/truth/info_state.py  (/info 최신 값 저장 + 우리 전차 정보 꺼내기)
#  - 왜 필요한가
#      1) 차체 방향: 지금까지는 '포탑 각도 + 보정값'으로 추정 -> 포탑을 돌리면 깨짐
#         -> /info의 playerBodyX(진짜 차체 방향, 실측: 0° = +z, 시계방향)를 바로 씀
#      2) 속도: 위치 변화로 계산하면 받는 시각이 흔들려 26, 31처럼 튐
#         -> /info의 playerSpeed(진짜 속도)를 바로 씀
#      3) /info와 /get_action은 따로 옴(둘 다 약 0.53초마다)
#         -> /info가 올 때마다 저장해 두고, /get_action에서 가장 최근 값을 꺼내 씀
#      4) /info에는 적 정답(위치, 포탑 방향)도 섞여 있음
#         -> 여기서는 저장만 하고 꺼내 주지 않음. 적 정보는 enemy_source.py(셀25)만 가져감
#  - 실측으로 확인한 필드 (logs/probe/15_probe_info_02)
#      playerBodyX = 차체 방향(°), playerBodyY/Z = 지형 기울기, playerTurretX = 포탑 방향(지도 기준, °)
#      playerSpeed = 속도(unit/초), distance = 적과의 거리
#  - 주의: /init에서 logMode: True 여야 /info가 옴
#  - 단독 실행(자체 점검): python -m experiments.planning.truth.info_state
# ============================================================
import math
import time
from dataclasses import dataclass, field


@dataclass
class OwnState:
    """우리 전차 정보 (실제 완성본에서도 계속 써도 되는 값)"""

    pos: tuple = (0.0, 0.0)  # (x, z)
    heading: float = 0.0  # 차체 방향 (0° = +z, 시계방향)
    pitch: float = 0.0  # 앞뒤 기울기 (playerBodyY)
    roll: float = 0.0  # 좌우 기울기 (playerBodyZ)
    turret_yaw: float = 0.0  # 포탑 방향 (지도 기준)
    turret_pitch: float = 0.0  # 포탑 위아래
    speed: float = 0.0  # 속도 (unit/초, 후진이면 음수일 수 있음)
    health: float = None


@dataclass
class EnemyTruth:
    """
    적 정답 (시뮬레이터가 알려 주는 진짜 값)
    !! 실제 완성본에서는 쓰면 안 됨 -> enemy_source.py(셀25)의 '정답지' 모드만 사용
    """

    pos: tuple = None  # (x, z)
    body_yaw: float = None  # 적 차체 방향 (enemyBodyX로 추정, M4 전에 확인)
    turret_yaw: float = None  # 적 포탑 방향 (enemyTurretX)
    turret_pitch: float = None
    speed: float = None
    health: float = None
    distance: float = None  # 시뮬레이터가 계산한 적과의 거리
    raw: dict = field(default_factory=dict)


def _f(d, key, default=None):
    """숫자 꺼내기 (없거나 이상하면 default)"""
    try:
        v = d.get(key, default)
        return default if v is None else float(v)
    except (TypeError, ValueError):
        return default


def _xz(d, key):
    """{x, y, z} 모양에서 (x, z) 꺼내기"""
    p = d.get(key) or {}
    if not isinstance(p, dict) or "x" not in p:
        return None
    return (float(p.get("x", 0.0)), float(p.get("z", 0.0)))


class InfoState:
    """/info 최신 값을 들고 있는 상자 (서버마다 1개)"""

    def __init__(self):
        self.own = OwnState()
        self._enemy = EnemyTruth()  # 밖에서 직접 쓰지 말 것 (enemy_source만)
        self.count = 0  # 받은 /info 수
        self.recv_time = None  # 마지막으로 받은 시각 (time.time())
        self.sim_time = None  # 시뮬레이터 시간 (/info의 time)

    # ---------- 받기 ----------
    def update(self, data):
        """/info 요청 본문(dict)을 받아서 저장"""
        if not isinstance(data, dict):
            return
        self.count += 1
        self.recv_time = time.time()
        self.sim_time = _f(data, "time", self.sim_time)

        pos = _xz(data, "playerPos")
        o = self.own
        if pos is not None:
            o.pos = pos
        o.heading = (_f(data, "playerBodyX", o.heading)) % 360
        o.pitch = _f(data, "playerBodyY", o.pitch)
        o.roll = _f(data, "playerBodyZ", o.roll)
        o.turret_yaw = (_f(data, "playerTurretX", o.turret_yaw)) % 360
        o.turret_pitch = _f(data, "playerTurretY", o.turret_pitch)
        o.speed = _f(data, "playerSpeed", o.speed)
        o.health = _f(data, "playerHealth", o.health)

        e = self._enemy
        e.pos = _xz(data, "enemyPos")
        e.body_yaw = _f(data, "enemyBodyX")
        e.turret_yaw = _f(data, "enemyTurretX")
        e.turret_pitch = _f(data, "enemyTurretY")
        e.speed = _f(data, "enemySpeed")
        e.health = _f(data, "enemyHealth")
        e.distance = _f(data, "distance")
        e.raw = {
            k: data.get(k)
            for k in (
                "enemyPos",
                "enemyBodyX",
                "enemyBodyY",
                "enemyBodyZ",
                "enemyTurretX",
                "enemyTurretY",
                "enemySpeed",
                "enemyHealth",
                "distance",
            )
        }

    # ---------- 꺼내기 (우리 전차) ----------
    @property
    def ready(self):
        """/info를 한 번이라도 받았나"""
        return self.count > 0

    def age(self):
        """마지막 /info 이후 지난 시간(초). 한 번도 안 왔으면 무한대"""
        return math.inf if self.recv_time is None else time.time() - self.recv_time

    def heading(self, fallback=None):
        """차체 방향. /info가 없거나 2초 넘게 안 왔으면 fallback(예: 예전 추정값)"""
        if not self.ready or self.age() > 2.0:
            return fallback
        return self.own.heading

    def speed(self, fallback=None):
        """속도 크기(unit/초). /info가 없거나 오래됐으면 fallback"""
        if not self.ready or self.age() > 2.0:
            return fallback
        return abs(self.own.speed)

    def summary(self):
        o = self.own
        return (
            f"/info {self.count}회 / 위치 ({o.pos[0]:.1f}, {o.pos[1]:.1f}) / 차체 {o.heading:.1f}° / "
            f"포탑 {o.turret_yaw:.1f}° / 속도 {o.speed:.1f} / 마지막 수신 {self.age():.2f}초 전"
        )


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    # 확인 서버에서 실제로 받은 값 일부 (직진 중, 17.5초)
    sample = {
        "time": 17.5,
        "distance": 109.146,
        "playerPos": {"x": 64.8, "y": 10.0, "z": 81.7},
        "playerSpeed": 9.758,
        "playerHealth": 100,
        "playerTurretX": 12.38,
        "playerTurretY": 0.0,
        "playerBodyX": 12.38,
        "playerBodyY": 3.35,
        "playerBodyZ": 0.14,
        "enemyPos": {"x": 149.99, "y": 10.0, "z": 149.85},
        "enemySpeed": 0.0,
        "enemyHealth": 100,
        "enemyTurretX": 185.02,
        "enemyTurretY": 0.0,
        "enemyBodyX": 185.0,
        "enemyBodyY": 359.45,
        "enemyBodyZ": 0.0,
    }
    s = InfoState()
    print(
        "받기 전:",
        "ready" if s.ready else "아직 없음",
        "/ heading(fallback=0) ->",
        s.heading(fallback=0.0),
    )
    s.update(sample)
    print("받은 뒤:", s.summary())
    print("  차체 방향 heading() ->", s.heading(), " (기대 12.38)")
    print("  속도 speed()        ->", s.speed(), " (기대 9.758)")
    print("  적 정보는 여기서 안 꺼내 줌 -> enemy_source.py(셀25)에서만 사용")
