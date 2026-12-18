# ============================================================
# 셀44-17: tank_autonomy/decide/planning/m4/turret.py  (적을 주시하되 포신이 장애물에 안 걸리게)
#  - 왜: 실제 A1 에서 포탑이 적을 보느라 옆으로 뻗은 포신이 진지 바위(Rock002_13)에 97번 부딪힘
#      부딪힌 자리 = 전차 중심에서 3.3 ~ 5.2 m, 포신 방향 ±15°, 땅에서 약 2 m
#  - 방법: 앞으로 HORIZON 틱 동안 지나갈 자리마다 '포신이 장애물에 닿는 방향'을 구하고,
#      포탑이 돌 수 있는 속도 안에서 (차체가 도는 만큼 같이 돌고 + 한 틱 22°) 안 닿으면서 적 방향에 가장 가까운 순서를 고름 (동적 계획)
#      -> 걸릴 곳에 닿기 전에 미리 비키고, 지나가면 바로 다시 적을 봄
# ============================================================
import numpy as np

BARREL = 5.6  # 중심 ~ 포신 끝 (m, 실제 충돌에서 잰 최대 5.2 + 0.4)
ROOM = 0.6  # 이 안이면 닿는 것으로 봄 (m). 셀44-19: 0.3 -> 0.6 (실제 A2·B1 에서 4번 진지 바위에 포신 끝이 한 번씩 닿음)
WIDE = 1.5  # 되도록 이만큼 떨어짐: 실제로 지나는 자리는 계획한 길과 1 m 안팎 다름
STEP = 5  # 각도 간격 (°)
N = 360 // STEP
PER_TICK = 22.0  # 포탑이 차체에 대해 한 틱에 도는 각 (°)
HORIZON = 9  # 내다보는 틱 (5.4초: 반대쪽까지 돌릴 수 있는 시간)
HIT, TIGHT = 1000.0, 30.0
YAWS = np.radians(np.arange(N) * STEP)


class Barrel:
    def __init__(self, boxes, room=ROOM):
        self.B = np.array([[o.x_min, o.x_max, o.z_min, o.z_max] for o in boxes], float).reshape(
            -1, 4
        ) + [-room, room, -room, room]
        self.wide = None if room >= WIDE else Barrel(boxes, WIDE)
        self.r = np.arange(1.5, BARREL + 0.01, 0.37)

    def touch(self, pts, yaws=YAWS):
        """(자리 수, 방향 수) bool: 그 자리에서 그 방향으로 포신을 두면 장애물에 닿나"""
        pts = np.asarray(pts, float)
        x = pts[:, 0][:, None, None] + np.sin(yaws)[None, :, None] * self.r
        z = pts[:, 1][:, None, None] + np.cos(yaws)[None, :, None] * self.r
        out = np.zeros(x.shape[:2], bool)
        for b in self.B[
            [
                bool(
                    (
                        np.hypot(
                            np.maximum(np.maximum(b[0] - pts[:, 0], pts[:, 0] - b[1]), 0),
                            np.maximum(np.maximum(b[2] - pts[:, 1], pts[:, 1] - b[3]), 0),
                        )
                        < BARREL
                    ).any()
                )
                for b in self.B
            ]
        ]:
            out |= ((x > b[0]) & (x < b[1]) & (z > b[2]) & (z < b[3])).any(axis=2)
        return out

    def choose(self, pts, turns, view, want):
        """pts = 다음 틱부터의 자리들, turns = 그동안 차체가 도는 각 (°, 틱마다), want = 틱마다 적 방향 (°) -> 다음 틱에 둘 포신 방향 (°)"""
        pts = np.asarray(pts, float)
        mid = np.r_[pts[:1], (pts[1:] + pts[:-1]) / 2]  # 틱과 틱 사이에 지나는 자리도
        bad = HIT * (self.touch(pts) | self.touch(mid)) + TIGHT * (
            self.wide.touch(pts) | self.wide.touch(mid)
        )
        if not bad.any():
            return want[0]  # 걸릴 게 없음 -> 그대로 적을 봄
        grid = np.arange(N) * STEP
        cost = np.abs((grid[None, :] - np.asarray(want)[:, None] + 180) % 360 - 180) / 180 + bad
        V = np.zeros(N)
        first = None
        for k in range(len(pts) - 1, -1, -1):
            lo, hi = (
                int(np.ceil((turns[k] - PER_TICK) / STEP)),
                int(np.floor((turns[k] + PER_TICK) / STEP)),
            )
            shifts = np.arange(lo, hi + 1)
            # y -> y + s 로 도는 동안 지나는 방향도 닿으면 안 됨
            go = []
            for s in shifts:
                way = range(1, abs(s)) if s else ()
                sweep = sum((np.roll(bad[k], -int(np.sign(s)) * j) for j in way), np.zeros(N))
                go.append(np.roll(cost[k] + V, -s) + sweep + 1e-3 * abs(s - turns[k] / STEP))
            go = np.array(go)
            V = go.min(axis=0)
            first = shifts[go.argmin(axis=0)]
        y = int(round(view / STEP)) % N
        goal = (y + first[y]) * STEP % 360
        near = (want[0] - goal + 180) % 360 - 180
        return want[0] if abs(near) <= STEP / 2 else float(goal)
