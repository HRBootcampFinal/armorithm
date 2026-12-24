# ============================================================
# 셀47-6: tank_autonomy/decide/planning/m5/baseline.py  (M5 비교 기준: 위험을 무시한 순수 최단경로 주행)
#  - 사용자 결정 (2026-12-22): 위험을 무시한 순수 최단경로와 같은 판에서 비교 (M5-6). M5-2 시뮬레이터 확인에도 씀
#  - 경로: 공통 A* (tank_autonomy/decide/planning/common/astar, 장애물 INFLATE 5 m) -> 둥글게 폄 -> 속도 계획  (M4 drive 와 같은 방법)
#    장애물 = m5_far.map 의 집·바위·나무 상자 전부 (prefabs 실측 크기). 강은 그냥 건넘 (M4 실측: 물속도 육지와 같음)
#  - 추종: M4 Follower 그대로 (안 멈추고 달리면서 꺾기). 도착 = Finish 반지름 FINISH_R m 원 안에 섬
#  - 포탑: 적 쪽으로 가장 짧게 회전 (사용자 결정: 우리 시야는 적 전차를 향해 최단으로). 지금은 적 정답 위치를 씀
# ============================================================
import math

import numpy as np

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m5 import prefabs as pf
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.sight import load_objects

FINISH_R = 6.0
TURRET_GAIN = 30.0  # 포탑 각도 오차가 이만큼이면 세기 1.0 (팀원 코드와 같은 값)
TURRET_DEAD = 2.0


def boxes(name=w.MAP_NAME):
    return [pf.box(o) for o in load_objects(name)]


def finish_area(p=w.FINISH, r=FINISH_R):
    return {"x": p[0], "z": p[1], "w": 2 * r, "h": 2 * r}


ROUTE_INFLATE = 7.0  # M5 우리 경로: 장애물 상자에서 이만큼 띄워 A* (공통 5 m 는 Finish 앞 바위에서 4.0 m 까지 붙음)
ROUND_CLEAR = 7.0  # 꺾인 곳을 둥글게 다듬을 때도 이만큼은 띄움 (M4 기본 4 m: 첫 실제 주행에서 바위 모서리를 긁음)
SPEED_CAP = 0.6  # 우리 최고 속도 = 19.3 m/s x 이 값 (적 전진 세기와 같음, 사용자 결정 전 추천값)


def make_route(
    B=None,
    start=w.START,
    finish=w.FINISH,
    inflate=ROUTE_INFLATE,
    round_clear=ROUND_CLEAR,
    speed_cap=SPEED_CAP,
):
    B = boxes() if B is None else B
    grid = build_grid(MapData("m5", 300, start, finish, B), inflate=inflate)
    r = astar(grid, start, finish)
    if not r.found:
        raise ValueError(f"경로 없음: {start} -> {finish} ({r.message})")
    old, d.CLEAR = d.CLEAR, round_clear
    try:
        pts = d._round(d._resample(smooth_path(grid, r.cells, start, finish)), B)
    finally:
        d.CLEAR = old
    s, v = d._speeds(pts)
    v = np.minimum(v, d.V_MAX * speed_cap)
    return d.Route(pts, s, v)


def turret_cmd(us, view, enemy):
    """포탑을 적 쪽으로 가장 짧게: (Q/E, 세기). E = 시계방향 (팀원 보정 기록: 'E 키 포탑 시계방향')"""
    if us is None or view is None or enemy is None:
        return "", 0.0
    err = d.adiff(d.bearing(us, enemy), view)
    if abs(err) < TURRET_DEAD:
        return "", 0.0
    return ("E" if err > 0 else "Q"), round(min(1.0, abs(err) / TURRET_GAIN), 3)


def simulate(route=None, B=None, heading=None, limit=120.0, delay=d.TICK):
    """모의 주행 (M4 Physics, 상자에 닿으면 충돌로 셈) -> 요약 dict"""
    B = boxes() if B is None else B
    route = route or make_route(B)
    F = d.Follower(route, B, finish=finish_area())
    if heading is None:
        heading = d.bearing(route.pts[0], route.pts[min(15, len(route.pts) - 1)])
    car = d.Physics(*route.pts[0], heading=heading)
    applied, t, traj, min_clear = ("STOP", 1.0, "", 0.0), 0.0, [], math.inf
    while t < limit and F.phase != "done":
        cmd = F.step((car.x, car.z), car.h, car.v)
        for k in range(d.SUB):
            car.run(applied if (k + 0.5) * d.TICK / d.SUB < delay else cmd, d.TICK / d.SUB)
            traj.append((t + (k + 1) * d.TICK / d.SUB, car.x, car.z, car.h, car.v))
            min_clear = min(min_clear, d.clearance((car.x, car.z), B))
        applied = cmd
        t += d.TICK
    T = np.array(traj)
    return {
        "arrived": F.phase == "done",
        "time": round(t, 1),
        "length": round(route.length),
        "min_clear": round(min_clear, 1),
        "guard_stops": F.guard_stops,
        "v_max": round(float(T[:, 4].max()), 1),
        "traj": T,
        "route": route,
    }
