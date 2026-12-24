# 셀44-17: 적을 보되 포신이 장애물에 안 걸리는지
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀

import itertools
import math

import numpy as np

from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import turret as tr

BOXES = ob.load_boxes()[0]
B = tr.Barrel(BOXES)


def test_real_a1_contacts_are_seen():
    """실제 A1 (12-18 13:04) 에서 포신이 바위에 닿았던 순간들 (자리, 포신 방향) -> 닿는다고 봐야 함"""
    real = [
        ((156.93, 25.23), 353.7),
        ((156.75, 24.46), 357.1),
        ((153.79, 24.68), 48.9),
        ((153.95, 24.37), 40.3),
        ((153.85, 24.25), 38.8),
    ]
    wide = tr.Barrel(BOXES, 0.6)
    assert sum(bool(wide.touch([p], np.radians([v]))[0, 0]) for p, v in real) >= 4


def test_open_ground_just_watches():
    """주변에 아무것도 없으면 그대로 적 방향"""
    assert (
        B.choose(
            [(200.0, 30.0 + k) for k in range(tr.HORIZON)],
            [0.0] * tr.HORIZON,
            10.0,
            [77.0] * tr.HORIZON,
        )
        == 77.0
    )


def test_swings_away_before_the_rock():
    """진지 4 앞 바위 옆을 지나 들어가는 길: 포탑 속도 안에서 돌면서, 어느 틱에도 포신이 안 닿음"""
    path = (
        [(172 - 3.2 * k, 46 - 3.6 * k) for k in range(5)]
        + [(155.5 - 3.5 * k, 23.5) for k in range(5)]
        + [(143.0, 25.0)] * 10
    )
    heads = [d.bearing(a, b) if a != b else 290.0 for a, b in itertools.pairwise(path)]
    enemy, view = (140.5, 150.9), 345.0
    straight = [d.bearing(p, enemy) for p in path]
    assert any(
        B.touch([p], np.radians([w]))[0, 0] for p, w in zip(path, straight)
    )  # 적만 보고 있으면 걸리는 길
    for k in range(1, len(path) - tr.HORIZON):
        turns = [
            d.adiff(heads[min(j, len(heads) - 1)], heads[min(j, len(heads) - 1) - 1])
            for j in range(k, k + tr.HORIZON)
        ]
        turns = [max(-24.0, min(24.0, t)) for t in turns]
        goal = B.choose(path[k : k + tr.HORIZON], turns, view, straight[k : k + tr.HORIZON])
        step = max(-24.0, min(24.0, d.adiff(goal, view + turns[0])))
        view = (view + turns[0] + step) % 360
        assert not B.touch([path[k]], np.radians([view]))[0, 0], k


def test_ahead_starts_from_where_we_really_are():
    """실제 B1 (15:57): 계획한 길에서 2 m 벗어나 있었는데, 길 위로 순간 이동한다고 보고 포신을 늦게 비킴 -> 예측이 실제 달린 자리와 같아야 함"""
    pts = np.array([(200.0, 30.0 + 0.5 * k) for k in range(200)])
    s = np.arange(200) * 0.5
    F = d.Follower(d.Route(pts, s, np.full(200, 8.0)), [], start="drive", last=("W", 0.4, "", 0.0))
    car = d.Physics(202.0, 40.0, 0.0)
    car.v = 8.0
    now, cmd = F.last, F.step((car.x, car.z), car.h, car.v)
    was = (F.i, F.phase, F.last)
    ahead, _ = F.ahead((car.x, car.z), car.h, car.v, cmd, 5)
    assert (F.i, F.phase, F.last) == was  # 내다보기가 실제 주행 상태를 바꾸면 안 됨
    for p in ahead:
        car.run(now, d.LAG)
        car.run(cmd, d.TICK - d.LAG)
        assert math.dist(p, (car.x, car.z)) < 0.05
        now, cmd = cmd, F.step((car.x, car.z), car.h, car.v)
    assert ahead[0][0] > 201.0  # 한 틱에 길 위로 순간 이동하지 않음
