# 셀45-1: 무작위 시작 배치 (tank_autonomy/decide/planning/m4/random_start.py, data/maps/m4_random.json)
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀

import json
import math

import pytest

from tank_autonomy.decide.planning.common.water import is_water
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import random_start as rs
from tank_autonomy.decide.planning.m4 import scenario as sn
from tank_autonomy.decide.planning.m4 import sight as si

SC = json.loads(sn.RANDOM.read_text(encoding="utf-8"))
S, BOXES = si.Sight(), ob.load_boxes()[0]


@pytest.mark.parametrize("name", sorted(SC))
def test_random_start_meets_requirements(name):
    """200 m 넘게 떨어져 시작 -> 150 m 안에서 만남, 만난 순간 불리함 (적 출발이 빠르거나 늦어도)"""
    sc = SC[name]
    assert math.dist(sc["start"], sc["spot"]) >= 200
    for p in (sc["start"], sc["spot"]):
        assert rs.flat(tuple(p), S, BOXES) and not is_water(*p)
    tl = sn.Timeline(
        route=d.make_route("short", start=tuple(sc["start"]), boxes=BOXES), heading=0.0
    )
    r, why = rs.meet(sc, tl, S)
    assert r is not None, why
    assert r["dist"] <= 150
    if sc.get("aimed"):  # 셀45-3: 만나는 자리가 ±11 m 달라져도 불리
        assert rs.surely(sc, tl, S, [sn.play(sc, tl, S, lag) for lag in sn.LAGS])


def test_fixed_and_random_names_do_not_mix():
    assert set(sn.load()).isdisjoint(SC) and set(sn.load_all()) == set(sn.load()) | set(SC)


def test_server_starts_us_at_the_random_place():
    import experiments.planning.m4.sim_stage5 as s5

    s5.setup("R1")
    j = s5.app.test_client().get("/init").get_json()
    assert [j["blStartX"], j["blStartZ"]] == SC["R1"]["start"] and [
        j["rdStartX"],
        j["rdStartZ"],
    ] == SC["R1"]["spot"]
    assert (
        math.dist(s5.ROUTE.pts[0], SC["R1"]["start"]) < 1
        and math.dist(s5.ROUTE.pts[-1], (23, 276)) < 2
    )
    s5.setup("A2")
    j = s5.app.test_client().get("/init").get_json()
    assert (j["blStartX"], j["blStartZ"]) == (279, 19)


def test_enemy_is_never_faster_than_a_tank():
    sc = {"spot": [0.0, 0.0], "goal": [0.0, 250.0]}
    v = [(sn.enemy_at(sc, t + 1)[1] - sn.enemy_at(sc, t)[1]) for t in range(14)]
    assert max(v) <= d.V_MAX + 0.01 and v[-1] > 19


def test_new_layouts_meet_a_moving_enemy():
    """셀45-2: R11 부터는 적이 아직 달리는 중에 만남 (R1 ~ R10 은 서 있는 적)"""
    new = [s for s in SC.values() if s.get("aimed")]
    assert len(new) >= 5
    assert all(math.dist(s["expect"]["enemy"], s["goal"]) >= rs.MOVING for s in new)


def test_real_r11_was_not_surely_unfavorable():
    """실제 R11: 적 포신이 148° 반대쪽이라 불리하지 않았고, Finish 로 감 -> 이런 배치는 이제 걸러져야 함"""
    sc = {
        "kind": "R",
        "start": [280.2, 53.3],
        "spot": [85.3, 226.0],
        "goal": [26.6, 223.6],
        "moving": True,
        "trigger_m": 119.9,
        "gun": [267.7, 0.0],
    }
    tl = sn.Timeline(
        route=d.make_route("short", start=tuple(sc["start"]), boxes=BOXES), heading=0.0
    )
    assert not rs.surely(sc, tl, S, [sn.play(sc, tl, S, lag) for lag in sn.LAGS])
