# ============================================================
# 셀47-7: tank_autonomy/decide/planning/m5/pose.py  (M5 차체 방향 추정: 시뮬레이터가 차체 방향을 안 줌)
#  - M4 Pose (experiments/planning/m4/sim_stage5.Pose) 와 같은 방법: 차체 방향 = 포탑 각도(/get_action turret.x) - rel + offset
#      rel = 우리가 포탑 명령으로 돌린 각 (명령 세기 x 40°/s x 시간), offset = 실제 움직인 방향으로 맞추는 보정
#  - 문제 (M5-2 첫 실제 주행, logs/M5/m5_2_drive_1222_115801.csv, 2026-12-22)
#      포탑을 계속 돌리면 rel 이 조금씩 틀어짐. M4 는 offset 을 '곧게 달리고(차체가 8° 안 돎) 오차 40° 안일 때만, 20% 씩' 맞춤
#      -> 우리: Finish 앞 커브에서 추정이 수십 도 틀어져 바위에 부딪히고, 제자리 회전 중엔 반대로 추정해서 맵 끝까지 감
#      -> 적 (포탑을 늘 흔듦): 추정이 30° 넘게 틀어져 집 벽에 비스듬히 가다 끼임
#  - 바꾼 것
#      1) 달리는 중(3 m/s 넘음, 앞으로)이면 차체가 30° 안으로 돌 때도 맞추고, 50% 씩
#      2) 오차가 45° 넘는 일이 두 번 연속이면 한 번에 맞춤 (M4 는 40° 넘으면 영영 안 맞췄음)
#      3) 뒤로 갈 때(forward=False)는 맞추지 않음
#  - 우리 전차 쪽은 제자리 회전·느릴 때 포탑을 안 돌림 (experiments/planning/m5/enemy_m5_run.Ours) -> 그동안 rel 이 그대로라 추정이 정확
# ============================================================
import math

from tank_autonomy.decide.planning.m4 import drive as d

TURRET_RATE = 40.0  # 포탑 좌우 °/s (세기 1.0). logs/probe/20_probe_turret.csv: E 40.0, Q 38.0, 세기 0.5 면 20.1
FIX_SPEED = 3.0
FIX_TURN = 30.0
FIX_GAIN = 0.5
FIX_BIG = 45.0


class PoseM5:
    def __init__(self):
        self.pos = self.heading = self.speed = None
        self.offset = 0.0
        self.view = self.gun_pitch = None
        self.rel = 0.0
        self.turret_cmds = [0.0, 0.0]  # [앞 틱, 이번 틱] 부호 있는 포탑 좌우 세기 (E +)
        self.at = None
        self.prev = None  # (시각, 위치, 포탑 각도, rel)
        self.big = 0
        self.fixes = 0  # 한 번에 맞춘 횟수 (기록용)

    def update(self, data, now, forward=True):
        try:
            pos = (float(data["position"]["x"]), float(data["position"]["z"]))
            tur = float(data["turret"]["x"]) % 360
            self.gun_pitch = float(data["turret"].get("y") or 0.0)
        except (KeyError, TypeError, ValueError):
            return False
        if self.at is not None:
            dt = min(now - self.at, 2.0)
            lag = min(dt, d.LAG_REAL)
            self.rel = d.adiff(
                self.rel
                + TURRET_RATE * (self.turret_cmds[0] * lag + self.turret_cmds[1] * (dt - lag)),
                0.0,
            )
        self.at = now
        self.turret_cmds[0] = self.turret_cmds[1]
        if self.prev is None or math.dist(pos, self.prev[1]) > 30:
            self.speed, self.prev, self.rel, self.turret_cmds = (
                0.0,
                (now, pos, tur, 0.0),
                0.0,
                [0.0, 0.0],
            )
        elif now - self.prev[0] >= 0.2:
            t0, p0, tur0, rel0 = self.prev
            self.speed = math.dist(pos, p0) / (now - t0)
            turn = d.adiff(tur - self.rel, tur0 - rel0)
            if forward and self.speed > FIX_SPEED and abs(turn) < FIX_TURN:
                err = d.adiff(d.bearing(p0, pos), tur0 - rel0 + turn / 2 + self.offset)
                if abs(err) < FIX_BIG:
                    self.offset += FIX_GAIN * err
                    self.big = 0
                else:
                    self.big += 1
                    if self.big >= 2:
                        self.offset += err
                        self.big = 0
                        self.fixes += 1
            self.prev = (now, pos, tur, self.rel)
        self.pos, self.heading, self.view = pos, (tur - self.rel + self.offset) % 360, tur
        return True
