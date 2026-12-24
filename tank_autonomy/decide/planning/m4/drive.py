# ============================================================
# 셀43-5: tank_autonomy/decide/planning/m4/drive.py  (M4 주행: 둥근 경로 + 속도 계획 + 안 멈추는 추종기)
#  - 왜 M3 주행을 안 쓰나: M3 control 은 크게 꺾을 때 STOP -> 제자리 회전. M4 요구는 '안 멈추고 달리면서 꺾기'
#  - 실측 (M4-2, logs/M4/m4_2_drive_1217_170947.csv)
#      최고 19.3 m/s, 가속 2.4 m/s², W 세기 w -> 속도 19.3 × w
#      달리면서 A/D 세기 s -> 초당 40° × s (속도는 거의 그대로), 물속도 육지와 같음
#      STOP 은 30 m/s² (한 틱이면 거의 섬), W 세기만 낮추면 천천히 줄어듦
#  - 그래서
#      1) 경로: A* -> 꺾인 자리를 둥글게 폄 (장애물에서 CLEAR m 는 지키면서)
#      2) 속도: 경로의 굽은 정도로 '그 자리를 돌 수 있는 속도'를 정하고, 뒤에서부터 훑어서 미리미리 줄임 (DECEL 은 느리게 잡음)
#      3) 추종: 명령이 한 틱(0.55초) 뒤에 먹으니 한 틱 뒤 자리를 예상해서, 경로 위 앞쪽 점을 향해 핸들 세기를 냄 (pure pursuit)
#      *) 첫 시뮬레이터 주행 (m4_3_short_1217_174003): 핸들이 매 틱 -1 ↔ +1 로 떨며 4 m 지그재그
#         원인: 명령이 '정확히 한 틱 뒤'에 먹는다고 예상했는데 실제로는 더 일찍 먹음 (모의 주행에 지연 0.35초를 넣으면 재현)
#         -> 예상 지연 LAG, 앞을 보는 거리 LOOK_K 를 늘려 지연 0.1 ~ 0.55초 어디서든 안 떨게 함
#      *) M4-5 (셀44-1): 달리다 진지로 갈아탈 때 쓰는 옵션 두 가지
#         start="drive", last=<지금 먹고 있는 명령>: 제자리 맞춤 없이 달리던 채로 새 경로를 따라감
#         brake_to_center: 진지 원은 작음 (진지1 은 21 x 5 m) -> 한 틱(0.55초)에 10 m 가는 속도로 '서기 시작'할 틱을 잘못 고르면 원 밖에 섬
#           지금 STOP 하면 서는 자리 u = (남은 거리 - 제동 거리), 한 틱 더 가면 u - v·TICK
#           -> 지금 서는 쪽이 중심에 더 가까우면 (u < v·TICK/2) STOP. 선 뒤 원 밖이면 천천히 기어서 들어감
#           도착 판정은 원을 15% 줄여서 (원 가장자리에서 서는 건 그림 읽는 오차에 따라 운)
#      *) 셀44-8: 달리다 뒤쪽 진지로 돌 때와 원에 기어들 때
#         겨누는 점이 옆(90°)보다 뒤면 핸들 최대: sin(각도)로만 계산하면 바로 뒤쪽(180°)에서 0 -> 안 돌고 맵 밖까지 직진했음
#         원 밖에 서서 천천히 기어갈 때도 중심 쪽으로 핸들을 냄, 지나쳤으면 다시 섬 (전에는 직진만 해서 원을 지나 끝없이 감)
#      4) STOP 은 출발 방향 맞춤, 도착, '이대로면 박는다' 세 경우에만
# ============================================================
import copy
import itertools
import json
import math
from dataclasses import dataclass

import numpy as np

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.m4 import obstacles as ob

V_MAX, ACCEL, BRAKE = 19.3, 2.4, 30.0
YAW_FULL = 40.0  # 핸들 세기 1.0 일 때 °/s
TICK = 0.60  # 명령 간격 (초). 셀44-10: 실제 A2 기록 평균 0.599 (0.55 ~ 0.66)
CREEP = 10.0  # 진지까지 이만큼 안이면 안전장치로 서도 길을 새로 찾지 않고 천천히 들어감 (m)
LAG_REAL = 0.10  # 명령이 실제로 먹기까지 (초). 셀44-10: 같은 기록에서 0.08 이 가장 잘 맞음 (0.1 오차 0.85°, 0.3 이면 2.7°)
LAG = 0.25  # 핸들 계산이 가정하는 지연: 0.25 면 실제 지연이 0 ~ 0.6초 어디여도 안 멈추고 안 떪 (0.1 은 늦을 때 멈춤, 0.3 은 빠를 때 떪)
SUB = 12  # 모의 주행: 한 틱을 이만큼 나눔 (0.05초)
LOOK_K, LOOK_MAX = 1.3, 26.0  # 앞을 보는 거리 = LOOK_K × 속도: 짧으면 지연 때문에 좌우로 떪
PIVOT_GAIN = 0.6  # 제자리 회전: 한 번에 남은 각의 이만큼만 (지연이 달라도 넘치지 않게)
YAW_PLAN = 26.0  # 속도 계획에 쓰는 °/s (나머지는 경로를 벗어났을 때 되돌아오는 몫)
DECEL = 1.2  # W 세기를 낮춰서 줄이는 감속 (느리게 잡음)
V_MIN = 6.0
HOLD_V = 10.0  # 끝까지 꺾는 동안의 목표 속도 (m/s): 느릴수록 안쪽으로 돎 (W 를 놓으면 1초에 1.3 m/s 씩 줄어듦)
WIDE_R = 2.6  # 중심이 장애물에 이보다 가까워지면 앞 모서리가 닿을 수 있음 -> 더 트인 핸들이 있으면 그쪽으로 (m)
DODGE = 6  # 피할 핸들은 이만큼 앞까지 트여 있어야 함 (x 0.2초)
CLEAR = 4.0  # 경로와 장애물 상자 사이 (전차 반폭 1.8 + 추종 오차)
ROUTES = {  # 이름 -> 지나갈 점들 (없으면 최단)
    "short": [],
    "mid": [(196, 78), (135, 101), (97, 150), (62, 236)],
}


def load_places(map_name=ob.MAP_NAME):
    return json.loads((ob.MAPS / f"{map_name}_checkpoints.json").read_text(encoding="utf-8"))


def adiff(a, b):
    return (a - b + 180) % 360 - 180


def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def clearance(p, boxes):
    """점에서 가장 가까운 장애물 상자까지 거리 (안이면 0)"""
    return min(
        (
            math.hypot(
                max(o.x_min - p[0], 0, p[0] - o.x_max), max(o.z_min - p[1], 0, p[1] - o.z_max)
            )
            for o in boxes
        ),
        default=math.inf,
    )


class Near:
    """clearance(p) < far 인지만 빠르게: 그 둘레 칸(CELL m)에 걸리는 상자만 봄. 결과는 clearance 와 같음"""

    CELL = 10.0

    def __init__(self, boxes, far):
        self.far, self.cells = far, {}
        for o in boxes:
            lo = [math.floor((v - far) / self.CELL) for v in (o.x_min, o.z_min)]
            hi = [math.floor((v + far) / self.CELL) for v in (o.x_max, o.z_max)]
            for i in range(lo[0], hi[0] + 1):
                for j in range(lo[1], hi[1] + 1):
                    self.cells.setdefault((i, j), []).append(o)

    def __call__(self, p):
        some = self.cells.get((math.floor(p[0] / self.CELL), math.floor(p[1] / self.CELL)))
        return some is not None and clearance(p, some) < self.far


_NEAR = {}


def near_box(boxes, far):
    key = (id(boxes), far)
    if key not in _NEAR or _NEAR[key][0] is not boxes:
        _NEAR[key] = (boxes, Near(boxes, far))
    return _NEAR[key][1]


_ARR = {}  # 상자 목록 -> 배열 (매번 새로 만들지 않게)


def clearance_min(pts, boxes):
    """경로 점들이 장애물 상자와 가장 가까운 거리 (벡터 계산)"""
    if not boxes:
        return math.inf
    if _ARR.get(id(boxes), (None,))[0] is not boxes:
        _ARR[id(boxes)] = (boxes, np.array([[o.x_min, o.x_max, o.z_min, o.z_max] for o in boxes]))
    B, (x0, z0), (x1, z1) = _ARR[id(boxes)][1], pts.min(axis=0), pts.max(axis=0)
    far = np.hypot(
        np.maximum(np.maximum(B[:, 0] - x1, 0), x0 - B[:, 1]),
        np.maximum(np.maximum(B[:, 2] - z1, 0), z0 - B[:, 3]),
    )
    best = math.inf
    for k in (
        B[far < 10.0],
        B[far >= 10.0],
    ):  # 셀45-5: 길 둘레의 상자부터. 10 m 안에서 나오면 먼 상자는 볼 필요 없음
        if len(k) and best >= 10.0:
            dx = np.maximum(
                np.maximum(k[None, :, 0] - pts[:, None, 0], 0), pts[:, None, 0] - k[None, :, 1]
            )
            dz = np.maximum(
                np.maximum(k[None, :, 2] - pts[:, None, 1], 0), pts[:, None, 1] - k[None, :, 3]
            )
            best = min(best, float(np.hypot(dx, dz).min()))
    return best


@dataclass
class Route:
    pts: np.ndarray  # (N, 2) 1 m 간격
    s: np.ndarray  # 누적 거리
    v: np.ndarray  # 그 자리 목표 속도
    hold: tuple = None  # 셀45-7: (+1 오른쪽 / -1 왼쪽, 방향 °) 차체가 그 방향이 될 때까지 길을 안 따라가고 핸들을 끝까지 꺾음

    @property
    def length(self):
        return float(self.s[-1])


def _resample(pts, step=1.0):
    pts = np.asarray(pts, float)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    t = np.linspace(0, s[-1], int(s[-1] / step) + 2)
    return np.c_[np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])]


def _round(pts, boxes, passes=2500):
    """양옆 점의 가운데 쪽으로 조금씩 당김 = 꺾인 자리가 둥글어짐. 장애물에 CLEAR 보다 가까워지는 점은 안 옮김"""
    p = pts.copy()
    B = (
        np.array([[o.x_min, o.x_max, o.z_min, o.z_max] for o in boxes])
        if boxes
        else np.zeros((0, 4))
    )

    def clear(q):
        if not len(B):
            return np.full(len(q), np.inf)
        dx = np.maximum(np.maximum(B[None, :, 0] - q[:, None, 0], 0), q[:, None, 0] - B[None, :, 1])
        dz = np.maximum(np.maximum(B[None, :, 2] - q[:, None, 1], 0), q[:, None, 1] - B[None, :, 3])
        return np.hypot(dx, dz).min(axis=1)

    for k in range(passes):
        q = p.copy()
        q[1:-1] = p[1:-1] + 0.5 * ((p[:-2] + p[2:]) / 2 - p[1:-1])
        d0, d1 = clear(p), clear(q)
        ok = (d1 >= CLEAR) | (d1 >= d0)
        p[ok] = q[ok]
        if k % 100 == 99:
            p = _resample(p)
    return _resample(p)


def _speeds(pts):
    n, k = len(pts), 4
    h = np.degrees(np.arctan2(*np.gradient(pts, axis=0).T))
    i = np.arange(n)
    a, b = np.maximum(0, i - k), np.minimum(n - 1, i + k)
    turn = np.abs(adiff(h[b], h[a]))
    v = np.where(
        (turn > 0.5) & (b > a),
        np.clip((b - a) / np.radians(np.maximum(turn, 0.5)) * math.radians(YAW_PLAN), V_MIN, V_MAX),
        V_MAX,
    )
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    w = (
        v**2 + 2 * DECEL * s
    )  # 앞의 느린 자리에 맞춰 미리 감속: v[i]² <= v[j]² + 2·DECEL·(s[j] - s[i]), j > i
    return s, np.sqrt(np.minimum.accumulate(w[::-1])[::-1] - 2 * DECEL * s)


def make_route(name="short", start=None, finish=None, boxes=None):
    P = load_places()
    start = start or (P["start"]["x"], P["start"]["z"])
    finish = finish or (P["finish"]["x"], P["finish"]["z"])
    if boxes is None:
        boxes = ob.load_boxes()[0]
    grid = build_grid(MapData("m4", 300, start, finish, boxes))
    stops = [start, *ROUTES[name], finish]
    raw = []
    for a, b in itertools.pairwise(stops):
        r = astar(grid, a, b)
        if not r.found:
            raise ValueError(f"경로 없음: {a} -> {b} ({r.message})")
        leg = smooth_path(grid, r.cells, a, b)
        raw += leg if not raw else leg[1:]
    pts = _round(_resample(raw), boxes)
    s, v = _speeds(pts)
    return Route(pts, s, v)


class Follower:
    """한 틱: (시각, 위치, 차체 방향, 속도) -> (W/STOP, 세기, ''/A/D, 세기)"""

    def __init__(self, route, boxes, finish=None, start="align", last=None, brake_to_center=False):
        self.r, self.boxes = route, boxes
        self.hits, self.wide = near_box(boxes, 1.6), near_box(boxes, WIDE_R)
        f = finish or load_places()["finish"]
        self.finish = f
        self.i = 0
        self.hold = route.hold
        self.phase = start  # align -> drive -> arrive -> done
        self.last = self.prev = last or ("STOP", 1.0, "", 0.0)
        self.guard_stops = 0
        self.brake_to_center = brake_to_center
        self.done_scale = 0.85 if brake_to_center else 1.0

    def _inside_finish(self, p, scale=1.0):
        f = self.finish
        return ((p[0] - f["x"]) / (f["w"] / 2 * scale)) ** 2 + (
            (p[1] - f["z"]) / (f["h"] / 2 * scale)
        ) ** 2 <= 1

    def _open_to_finish(self, p):
        """지금 자리에서 도착점까지 곧장 가도 장애물에 안 닿나"""
        f = (self.finish["x"], self.finish["z"])
        n = int(math.dist(p, f) / 0.5) + 2
        return not any(
            self.hits((p[0] + (f[0] - p[0]) * k / n, p[1] + (f[1] - p[1]) * k / n))
            for k in range(n + 1)
        )

    def _pending(self):
        """이미 보냈고 곧 먹을 회전량 (°): 빼고 계산하지 않으면 제자리 회전이 좌우로 끝없이 떪"""
        return YAW_FULL * self.last[3] * LAG * {"D": 1, "A": -1}.get(self.last[2], 0)

    def ahead(self, pos, heading, speed, cmd, n):
        """지금 명령대로 가면 앞으로 n 틱 동안 있을 자리와, 틱마다 차체가 도는 각 (°).
        셀44-20: 계획한 길 위에 있다고 보지 않고, 지금 자리에서 실제처럼 미리 달려 봄 (실제 B1 에서 길을 2 m 벗어나 포신이 바위에 닿음)"""
        F, car = copy.copy(self), Physics(*pos, heading=heading)
        car.v, F.last, now = abs(speed), cmd, self.prev
        out, turns = [], []
        for _ in range(n):
            h = car.h
            car.run(now, LAG)
            car.run(cmd, TICK - LAG)
            out.append((car.x, car.z))
            turns.append(adiff(car.h, h))
            now, cmd = cmd, F.step(out[-1], car.h, car.v)
        return out, turns

    @staticmethod
    def _gas(v, v_ref):
        """W 세기. 셀45-7: 낮은 세기로는 가속도 약함 -> 목표보다 느리면 한 틱에 목표 속도까지 올릴 만큼 세게 (실제 R16: 세기 0.31 로 5초 동안 기어감)"""
        return round(max(0.2, min(1.0, max(v_ref / V_MAX, (v_ref - v) / (ACCEL * TICK)))), 3)

    def _dodge(self, p, h, v, steer):
        """셀45-7: 이대로면 박을 때, 서기 전에 먼저 핸들을 바꿔 봄 (지금 핸들에 가까운 것부터) -> 안 박는 핸들 (+ 오른쪽) 또는 None"""
        for w in sorted((-1.0, -0.7, -0.4, 0.4, 0.7, 1.0), key=lambda w: abs(w - steer)):
            x, z, a = p[0], p[1], h
            for _ in range(DODGE):
                a += YAW_FULL * w * 0.2
                x += v * 0.2 * math.sin(math.radians(a))
                z += v * 0.2 * math.cos(math.radians(a))
                if self.wide((x, z)):
                    break
            else:
                return w
        return None

    def step(self, pos, heading, speed):
        self.prev = self.last  # 새 명령이 먹기 전까지 먹고 있는 명령
        self.last = cmd = self._step(pos, heading, abs(speed))
        return cmd

    def _step(self, pos, heading, v):
        stop = ("STOP", 1.0, "", 0.0)
        pts, s = self.r.pts, self.r.s
        win = slice(self.i, self.i + 60)
        self.i = win.start + int(np.argmin(np.hypot(pts[win, 0] - pos[0], pts[win, 1] - pos[1])))
        if self.phase == "done":
            return stop
        if self.phase == "align":
            aim = pts[min(len(pts) - 1, self.i + 15)]
            err = adiff(bearing(pos, aim), heading + self._pending())
            if abs(err) < 8:
                self.phase = "drive"
            elif v > 0.7:
                return stop
            else:
                return (
                    "STOP",
                    1.0,
                    ("D" if err > 0 else "A"),
                    max(0.1, min(1.0, PIVOT_GAIN * abs(err) / (YAW_FULL * TICK))),
                )
        left = self.r.length - s[self.i]
        if self.brake_to_center and self.phase == "drive":
            if left - (v * v / (2 * BRAKE) + v * 0.1) < v * TICK / 2:
                self.phase = "arrive"
                return stop
        elif (
            self.phase == "drive"
            and left < v * v / (2 * BRAKE) + v * TICK + 4
            and self._inside_finish(pos, 1.6)
        ):
            self.phase = "arrive"
        if self.phase == "arrive":
            if v < 0.7:
                if self._inside_finish(pos, self.done_scale):
                    self.phase = "done"
                    return stop
                err = adiff(
                    bearing(pos, (self.finish["x"], self.finish["z"])), heading + self._pending()
                )
                if abs(err) > 15:
                    return (
                        "STOP",
                        1.0,
                        ("D" if err > 0 else "A"),
                        min(1.0, PIVOT_GAIN * abs(err) / (YAW_FULL * TICK)),
                    )
                return "W", 0.25, "", 0.0
            if self.last[0] == "W" and v < 5.5 and not self._inside_finish(pos, self.done_scale):
                err = adiff(
                    bearing(pos, (self.finish["x"], self.finish["z"])), heading + self._pending()
                )
                if abs(err) > 60:  # 원을 지나침 -> 서서 다시 방향 맞춤
                    return stop
                w = min(1.0, PIVOT_GAIN * abs(err) / (YAW_FULL * TICK))
                return (
                    ("W", 0.25, "D" if err > 0 else "A", round(w, 3))
                    if w > 0.1
                    else ("W", 0.25, "", 0.0)
                )
            return stop

        # 새 명령이 먹을 때의 자리 (그때까지는 지금 먹고 있는 명령으로)
        sign = {"D": 1, "A": -1}.get(self.last[2], 0)
        yaw = YAW_FULL * self.last[3] * sign
        hm = math.radians(heading + yaw * LAG / 2)
        p1 = (pos[0] + v * LAG * math.sin(hm), pos[1] + v * LAG * math.cos(hm))
        h1 = heading + yaw * LAG
        near = slice(self.i, self.i + 60)
        j = self.i + int(np.argmin(np.hypot(pts[near, 0] - p1[0], pts[near, 1] - p1[1])))
        look = min(LOOK_MAX, max(7.0, LOOK_K * v))
        k = min(len(pts) - 1, int(np.searchsorted(s, s[j] + look)))
        aim = pts[k]
        alpha = math.radians(adiff(bearing(p1, aim), h1))
        dist = max(math.dist(p1, aim), 3.0)
        rate = math.degrees(max(v, 3.0) * 2 * math.sin(alpha) / dist)
        if abs(alpha) > math.pi / 2:
            rate = math.copysign(YAW_FULL, alpha)
        w_steer = min(1.0, abs(rate) / YAW_FULL)
        if self.hold is not None:
            rest = self.hold[0] * adiff(self.hold[1], h1)
            if rest > 5 and self.phase == "drive":
                rate, w_steer = self.hold[0], min(1.0, rest / (YAW_FULL * TICK))
            else:
                self.hold = None
        ahead = min(len(pts) - 1, int(np.searchsorted(s, s[j] + v * TICK)))
        v_ref = float(self.r.v[j : ahead + 1].min())
        if self.hold is not None:
            v_ref = min(v_ref, HOLD_V)

        # 이대로면 박는가: 한 틱 반 동안 지금 핸들로 가 봄
        if v > 2:
            x, z, h = p1[0], p1[1], h1
            for _ in range(4):
                h += YAW_FULL * w_steer * (1 if rate > 0 else -1) * 0.2
                x += v * 0.2 * math.sin(math.radians(h))
                z += v * 0.2 * math.cos(math.radians(h))
                if self.wide((x, z)) and not (self.brake_to_center and left < CREEP):  # noqa: SIM102
                    if (
                        away := self._dodge(p1, h1, v, w_steer * (1 if rate > 0 else -1))
                    ) is not None:
                        return (
                            "W",
                            self._gas(v, v_ref),
                            "D" if away > 0 else "A",
                            round(abs(away), 3),
                        )
                if self.hits((x, z)):
                    if self.brake_to_center and left < CREEP and self._open_to_finish(pos):
                        self.phase = "arrive"  # 셀44-21: 진지 바로 앞 -> 길을 새로 찾아 크게 돌지 않고, 서서 방향만 맞춰 천천히 들어감
                        return stop
                    self.guard_stops += 1
                    self.phase = "align"
                    return stop
        ad = "" if w_steer < 0.04 else ("D" if rate > 0 else "A")
        return "W", self._gas(v, v_ref), ad, round(w_steer if ad else 0.0, 3)


class Physics:
    """모의 주행용 전차 (M4-2 실측). 명령은 한 틱 늦게 먹음.
    셀45-7: 가속도 = ACCEL x W 세기 (실제 기록 667틱: 세기 1.0 -> 2.3, 0.6 -> 1.5, 0.4 -> 0.75, 0.2 -> 0.6 m/s²). 전에는 늘 2.4 로 봐서 다시 출발할 때 실제보다 빨랐음"""

    def __init__(self, x, z, heading=0.0, accel=ACCEL, decel=DECEL, yaw=YAW_FULL):
        self.x, self.z, self.h, self.v = x, z, heading, 0.0
        self.accel, self.decel, self.yaw = accel, decel, yaw

    def run(self, cmd, sec, dt=0.05):
        ws, ww, ad, aw = cmd
        steer = aw * {"D": 1, "A": -1}.get(ad, 0)
        for _ in range(round(sec / dt)):
            if ws == "W":
                top = V_MAX * ww
                self.v = (
                    min(top, self.v + self.accel * ww * dt)
                    if self.v < top
                    else max(top, self.v - self.decel * dt)
                )
            else:
                self.v = max(0.0, self.v - BRAKE * dt)
            self.h = (self.h + self.yaw * steer * dt) % 360
            self.x += self.v * dt * math.sin(math.radians(self.h))
            self.z += self.v * dt * math.cos(math.radians(self.h))


def simulate(name="short", heading=0.0, limit=240.0, tank=None, route=None, delay=TICK):
    """처음부터 끝까지 모의 주행 -> 요약 dict. delay: 명령이 먹기까지 (초, 0 ~ TICK). flips: 핸들이 세게 반대로 뒤집힌 횟수"""
    boxes = ob.load_boxes()[0]
    route = route or make_route(name, boxes=boxes)
    F = Follower(route, boxes)
    T = tank or {}
    car = Physics(*route.pts[0], heading=heading, **T)
    applied = ("STOP", 1.0, "", 0.0)
    t, traj, min_clear, stops_mid, moving = 0.0, [], math.inf, 0, False
    steer = []
    while t < limit and F.phase != "done":
        cmd = F.step((car.x, car.z), car.h, car.v)
        if F.phase == "drive" and car.v > 10:
            steer.append(cmd[3] * {"D": 1, "A": -1}.get(cmd[2], 0))
        for k in range(SUB):
            car.run(applied if (k + 0.5) * TICK / SUB < delay else cmd, TICK / SUB)
            traj.append((car.x, car.z, car.v))
            min_clear = min(min_clear, clearance((car.x, car.z), boxes))
        applied = cmd
        if F.phase == "drive":
            if moving and car.v < 1.0:
                stops_mid += 1
                moving = False
            elif car.v > 5:
                moving = True
        t += TICK
    xy = np.array([q[:2] for q in traj])
    flips = sum(a * b < 0 and min(abs(a), abs(b)) > 0.5 for a, b in itertools.pairwise(steer))
    dev = max(float(np.min(np.hypot(route.pts[:, 0] - x, route.pts[:, 1] - z))) for x, z in xy[::5])
    return {
        "arrived": F.phase == "done",
        "time": round(t, 1),
        "length": round(route.length),
        "min_clear": round(min_clear, 1),
        "stops_mid": stops_mid,
        "guard_stops": F.guard_stops,
        "flips": flips,
        "max_dev": round(dev, 1),
        "v_max": round(max(q[2] for q in traj), 1),
        "traj": xy,
        "route": route,
    }
