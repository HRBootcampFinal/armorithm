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

import numpy as np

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
TURN_V = 5.0  # 셀49-25: 길 바꿈 뒤 큰 꺾임(45~90°)은 서지 않고 이 속도(m/s)로 줄여서 달리며 꺾음 (40°/s -> 반지름 약 7 m)
ARRIVE_IN = 0.8  # 셀49-28: 지금 브레이크를 밟으면 설 자리가 도착 원(반지름 x 이 값) 안이면 그때 섬
ARRIVE_V = 6.0  #   도착 원으로 들어가는 동안 이 속도(m/s)까지
ARRIVE_LAG = 0.1  #   명령이 먹기까지 (초, 실측 0.08)
#   실제 1224_121408: 원 9.6 m 앞에서 'arrive' 로 바뀌자마자(6 m/s >= 5.5) 바로 브레이크 -> 원 밖 6.4 m 에 섬 -> 돌고 기어 들어가 3.5초
TURN_DONE = 15.0  #   새 길 방향과 차이가 이 안으로 들어오면 원래 속도 계획으로
#   실제 1223_160733: 틱마다 'W 0.4 한 번 -> 감속 STOP -> 다시 W 0.4' 를 되풀이해 18초 동안 0.1~0.8 m 씩만 움직임
CURVE_OVER = 2.0  # 셀49-31: 앞 커브를 돌 수 있는 속도보다 이만큼(m/s) 넘게 빠르면 핸들 꺾은 채 브레이크 한 번
CURVE_MIN_V = 7.0  #   이보다 느리면 안 밟음
#   실제 1224_144414 13.7초: 11.7 m/s 에서 새 길로 바꿈 -> 바로 앞이 급한 왼쪽 커브(약 66°). 페달만 떼면 1.2 m/s² 라 못 줄임
#   -> 15.5초 나무 (50,134) 앞에서 안전장치가 세움 -> 103° 제자리 회전 (그동안 카메라도 북쪽)
#   셀49-33: 실제 1224_174739 15.0초: 13 m/s 에서 밟자 한 틱에 0.6 m/s 까지 거의 섬 (가짜 시뮬레이터보다 셈) -> 바로 팀 L1급이 떠서
#   2.4초 동안 기어감 (-12점). -> (1) 지금 자리가 팀 L2급 이상이면 안 밟음 (2) 커브 자리가 장애물에서 WIDE_R(5.5 m) 안일 때만 밟음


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
        self.turning = False  # 셀49-25: 달리며 큰 꺾임 중 (TURN_V 로 줄임)
        self.n_curve_brake = 0  # 셀49-31: 커브 앞 브레이크 횟수

    def step(self, pos, heading, speed):
        import time

        now = time.monotonic()
        cmd = super().step(pos, heading, speed)
        if self.phase == "arrive":  # 셀49-28: 도착 원 안에서 서도록
            cmd = self._arrive(pos, heading, abs(speed or 0.0), cmd)
            self.last = cmd
            return cmd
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
        elif self.turning and cmd[0] == "W" and self._turn_left(pos, heading) > TURN_DONE:
            v = abs(speed or 0.0)
            # 4) 달리며 큰 꺾임: TURN_V 보다 빠르면 핸들을 꺾은 채 브레이크 한 번 (페달만 떼면 1.2 m/s² 로 천천히 줄어 길에서 8~14 m 벗어남),
            #    느리면 핸들을 꺾은 채 TURN_V 까지 밟음. 모의 주행 (11 m/s, 50~85°): 10초 뒤 서서 돌 때보다 28~33 m 더 감, 벗어남 4 m 안
            if v > TURN_V + 1.0:
                cmd = ("STOP", 1.0, cmd[2], cmd[3])
            else:
                cmd = ("W", min(cmd[1], d.Follower._gas(v, TURN_V)), cmd[2], cmd[3])
            if cmd[0] == "W" and c < SLOW_NEAR and cmd[1] > d.Follower._gas(v, SLOW_V):
                cmd = ("W", d.Follower._gas(v, SLOW_V), cmd[2], cmd[3])
        elif cmd[0] == "W" and self.phase == "drive" and self._curve_over(abs(speed or 0.0)):
            cmd = ("STOP", 1.0, cmd[2], cmd[3])  # 5) 셀49-31: 커브 앞 브레이크 (핸들은 그대로)
            self.n_curve_brake += 1
        elif (
            cmd[0] == "W" and c < SLOW_NEAR and cmd[1] > d.Follower._gas(abs(speed or 0.0), SLOW_V)
        ):
            # 2) 장애물 옆에서는 천천히 (SLOW_V 까지). 셀49-23 고침: 예전엔 세기를 0.41 로 묶어서 서 있다가 출발하면
            #    10초 넘게 3.8 m/s 밖에 못 냄 (실제 1224_100048 18~30초: 22 m 가는 데 11.7초) -> SLOW_V 보다 느리면 세게 밟음
            cmd = ("W", d.Follower._gas(abs(speed or 0.0), SLOW_V), cmd[2], cmd[3])
            self.n_slow += 1
        if self.turning and self._turn_left(pos, heading) <= TURN_DONE:
            self.turning = False
        self.last = cmd
        return cmd

    def _curve_over(self, v):
        """셀49-31: 앞(두 틱 거리 + 6 m) 커브 중 페달만 떼서는 못 맞추는 곳이 있나.
        경로 속도 계획(r.v)은 '멀리서부터 페달을 떼서 줄인다' 고 짰으므로, 길을 바꾼 직후처럼 이미 빠를 때만 걸림"""
        v_prev, self._v_prev = getattr(self, "_v_prev", v), v
        if (
            getattr(self, "risk_here", 0) >= 2
        ):  # 셀49-33: 위험 칸 안에서는 서지 않음 (실행 스크립트가 틱마다 넣음: 1 L3, 2 L2, 3 L1)
            return False
        v = min(v, v_prev)  # 속도 추정이 한 틱 튀는 것 무시 (가짜 주행 10.7 -> 15.6 -> 2.5)
        if v < CURVE_MIN_V:
            return False
        s, vv, j = self.r.s, self.r.v, self.i
        k = min(len(s) - 1, int(np.searchsorted(s, s[j] + v * d.TICK * 2 + 6.0)))
        if k <= j:
            return False
        seg, ds = vv[j : k + 1], np.maximum(0.0, s[j : k + 1] - s[j])
        curve = seg < float(vv.max()) - 1.0  # 경로 최고 속도 제한이 아니라 진짜 커브 자리만
        if not curve.any():
            return False
        need = np.sqrt(seg[curve] ** 2 + 2 * d.DECEL * ds[curve])
        if v <= float(need.min()) + CURVE_OVER:
            return False
        pts = self.r.pts[j : k + 1][curve]
        return any(
            self.wide((float(q[0]), float(q[1]))) for q in pts
        )  # 셀49-33: 장애물 옆 커브만 (트인 곳은 조금 벗어나도 괜찮음)

    def _stop_at(self, pos, heading, v):
        """지금 브레이크를 밟으면 서는 자리"""
        dd = v * ARRIVE_LAG + v * v / (2 * d.BRAKE)
        h = math.radians(heading)
        return (pos[0] + dd * math.sin(h), pos[1] + dd * math.cos(h))

    def _arrive(self, pos, heading, v, cmd):
        """셀49-28: 도착 단계. 예전(M4): 원 9.6 m 앞에서 속도 5.5 m/s 넘으면 바로 섬 -> 원 밖에 서서 돌고 페달 0.25 로 기어 들어감.
        이제: 지금 서면 설 자리가 원(ARRIVE_IN 배) 안일 때만 브레이크. 그 전까지는 원 가운데를 보며 ARRIVE_V 까지로 달림.
        이미 가운데를 지나쳤거나(가운데가 옆·뒤 60° 넘게) 서 있으면 예전 방식 (서서 방향 맞추고 천천히)"""
        if self.phase != "arrive":
            return cmd
        f = (self.finish["x"], self.finish["z"])
        if v >= 0.7:
            if self._inside_finish(
                self._stop_at(pos, heading, v), ARRIVE_IN
            ) or self._inside_finish(pos, ARRIVE_IN):
                return ("STOP", 1.0, "", 0.0)
            err = d.adiff(d.bearing(pos, f), heading + self._pending())
            if abs(err) > 60:
                return ("STOP", 1.0, "", 0.0)
            w = min(1.0, d.PIVOT_GAIN * abs(err) / (d.YAW_FULL * d.TICK))
            gas = (
                min(d.Follower._gas(v, ARRIVE_V), max(0.2, ARRIVE_V / d.V_MAX))
                if v >= ARRIVE_V - 0.5
                else d.Follower._gas(v, ARRIVE_V)
            )
            return (
                "W",
                gas,
                ("D" if err > 0 else "A") if w > 0.1 else "",
                round(w, 3) if w > 0.1 else 0.0,
            )
        if (
            cmd[0] == "W" and cmd[1] < 0.5
        ):  # 서 있다가 기어 들어가기: 페달 0.25 -> 3 m/s 까지 세게 (위에서 원 안에서 섬)
            return ("W", d.Follower._gas(v, 3.0), cmd[2], cmd[3])
        return cmd

    def _turn_left(self, pos, heading):
        """새 길 방향(15점 앞)과 지금 차체 방향 차이 (°)"""
        pts = self.r.pts
        aim = pts[min(len(pts) - 1, self.i + 15)]
        return abs(d.adiff(d.bearing(pos, aim), heading))
