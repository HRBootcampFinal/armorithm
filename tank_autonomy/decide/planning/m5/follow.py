# ============================================================
# 셀49-18: tank_autonomy/decide/planning/m5/follow.py  (M5 우리 주행: 실제 차체 크기로 장애물 피하기)
#  - 실제 1223_130017 (1판): Finish 앞 바위 줄(x 77.5~92.5, z 260~264)에 박혀 20초 갇힘
#      경로는 바위에서 8 m 떨어져 있었는데, 꺾이는 곳에서 4 m 넘게 벗어남 -> 앞코가 바위에 닿음 -> 그 자리에서 제자리 회전 시작
#      -> 모서리가 바위에 걸려 13초 동안 차체가 0° 돎 (D 를 계속 눌렀는데 184.7° 그대로)
#  - 원인: M4 추종기(tank_autonomy/decide/planning/m4/drive.Follower)의 '이대로면 박는다' 검사가 전차를 가운데 반지름 1.6 m 원으로 봄
#      실제 차체는 가운데에서 앞코까지 3.5 m (terrain.HALF_LEN), 옆 1.8 m -> 1.6 m 검사가 울리기 전에 앞코가 먼저 닿음
#      (M1·M4 맵은 장애물이 드물어 경로 여유만으로 안 닿았음. M5 맵은 Finish 앞에 바위가 줄지어 있음)
#  - 바꾼 것 (M4 코드는 그대로, M5 에서만 이 추종기를 씀)
#      1) 박는다 검사 = 가운데에서 HIT_R (앞코 3.5 + 여유 0.5) / 미리 핸들 트는 검사 = WIDE_R
#      2) 장애물이 SLOW_NEAR m 안이면 속도를 SLOW_V 이하로 (꺾이는 곳에서 덜 벗어나게)
#      3) 제자리 회전 전에 돌 자리가 있는지 봄: 회전하면 모서리가 그리는 원(반지름 3.9 m)이 장애물에 닿으면
#         장애물 반대쪽으로 먼저 조금 빠진 다음 돎
#  - away(): 끼였을 때 어느 쪽으로 빠질지 (앞에 막히면 뒤로, 뒤에 막히면 앞으로)
# ============================================================
import math

from tank_autonomy.decide.planning.common.terrain import HALF_LEN, HALF_WID
from tank_autonomy.decide.planning.m4 import drive as d

HIT_R = HALF_LEN + 0.5  # 4.0 m: 가운데가 장애물에 이보다 가까워지면 박음
WIDE_R = HIT_R + 1.5  # 5.5 m: 이보다 가까워지면 미리 핸들을 틀어 봄
PIVOT_R = math.hypot(HALF_LEN, HALF_WID) + 0.3  # 4.2 m: 제자리 회전에 필요한 둘레
SLOW_NEAR = 9.0  # 장애물이 이 안이면
SLOW_V = 8.0  # 속도를 이 이하로 (m/s)
BACK_W = 0.5  # 돌 자리를 만들려고 빠질 때 세기
ROOM_SEC = 1.5  # 셀49-20: 돌 자리 만들기는 한 번 정하면 이 시간 동안 이어서
ROOM_TRY = 3  #   이만큼 해도 자리가 안 나면 그냥 돎 (못 돌면 실행 스크립트의 회전 끼임 검사가 잡음)
#   실제 1223_160733: 틱마다 'W 0.4 한 번 -> 감속 STOP -> 다시 W 0.4' 를 되풀이해 18초 동안 0.1~0.8 m 씩만 움직임


def nearest(pos, boxes):
    """가장 가까운 장애물 상자의 가장 가까운 점과 거리"""
    best, q = math.inf, None
    for o in boxes:
        x = min(max(pos[0], o.x_min), o.x_max)
        z = min(max(pos[1], o.z_min), o.z_max)
        dd = math.hypot(pos[0] - x, pos[1] - z)
        if dd < best:
            best, q = dd, (x, z)
    return best, q


def away(pos, heading, boxes, w=0.6):
    """장애물에서 멀어지는 쪽 명령: 2 m 앞/뒤로 옮겼을 때 더 트인 쪽"""
    h = math.radians(heading)
    f = (pos[0] + 2 * math.sin(h), pos[1] + 2 * math.cos(h))
    b = (pos[0] - 2 * math.sin(h), pos[1] - 2 * math.cos(h))
    return ("W", w, "", 0.0) if nearest(f, boxes)[0] > nearest(b, boxes)[0] else ("S", w, "", 0.0)


class FollowerM5(d.Follower):
    def __init__(self, route, boxes, **kw):
        super().__init__(route, boxes, **kw)
        self.hits, self.wide = d.near_box(boxes, HIT_R), d.near_box(boxes, WIDE_R)
        self.n_make_room = 0
        self.n_slow = 0
        self.room_until, self.room_cmd, self.room_tries = 0.0, None, 0

    def step(self, pos, heading, speed):
        import time

        now = time.monotonic()
        cmd = super().step(pos, heading, speed)
        c, _ = nearest(pos, self.boxes)
        if self.phase != "align":
            self.room_tries = 0
        if now < self.room_until and self.phase == "align":
            cmd = self.room_cmd  # 3) 돌 자리 만들기 이어서
        elif (
            cmd[0] == "STOP"
            and cmd[2] in ("A", "D")
            and c < PIVOT_R
            and abs(speed or 0.0) < 1.0
            and self.room_tries < ROOM_TRY
        ):
            cmd = self.room_cmd = away(pos, heading, self.boxes, BACK_W)  # 3) 돌 자리 만들기 시작
            self.room_until = now + ROOM_SEC
            self.room_tries += 1
            self.n_make_room += 1
        elif cmd[0] == "W" and c < SLOW_NEAR and cmd[1] > SLOW_V / d.V_MAX:
            cmd = ("W", round(SLOW_V / d.V_MAX, 3), cmd[2], cmd[3])  # 2) 장애물 옆에서는 천천히
            self.n_slow += 1
        self.last = cmd
        return cmd
