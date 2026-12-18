"""셀43-6: M4-3 주행 검사. 장애물 79개를 넣고 모의 주행: 두 경로가 안 멈추고, 안 박고, Finish 에 서는지"""

from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀

import pytest

from tank_autonomy.decide.planning.m4 import drive as d

ROUTES = {n: d.make_route(n) for n in d.ROUTES}


@pytest.mark.parametrize("heading", [0, 90, 180, 270])
@pytest.mark.parametrize("name", list(ROUTES))
def test_reaches_finish_without_stopping(name, heading):
    r = d.simulate(name, heading=heading, route=ROUTES[name])
    assert r["arrived"]
    assert r["stops_mid"] == 0 and r["guard_stops"] == 0
    assert r["min_clear"] > 1.8  # 전차 반폭보다 멀리


@pytest.mark.parametrize(
    "tank",
    [{"accel": 2.9, "yaw": 36.0, "decel": 1.0}, {"accel": 2.1, "yaw": 44.0, "decel": 2.0}],
    ids=["fast-understeer", "slow-oversteer"],
)
@pytest.mark.parametrize("name", list(ROUTES))
def test_survives_model_error(name, tank):
    """실제 전차가 실측값과 10% 달라도 완주하는지"""
    r = d.simulate(
        name, heading=300, tank=tank, route=ROUTES[name], delay=0.3
    )  # 실측 지연 0.1 의 3배
    assert r["arrived"]
    assert r["min_clear"] > 1.8


def test_map_check_survives_init():
    """시뮬레이터는 Load Map 때 상자를 먼저 보내고, Start 를 누르면 그 뒤에 /init 을 부름 -> init 뒤에도 출발해야 함"""
    import experiments.planning.m4.sim_stage4 as s4

    s4.setup("short")
    c = s4.app.test_client()
    every = d.ob.load_boxes()[0]

    def send(bs):
        return c.post(
            "/update_obstacle",
            json={
                "obstacles": [
                    {"x_min": o.x_min, "x_max": o.x_max, "z_min": o.z_min, "z_max": o.z_max}
                    for o in bs
                ]
            },
        )

    for boxes in ([], every, [], every):  # 실제 로그 순서: 0개, 79개, 0개, 79개
        send(boxes)
    c.get("/init")
    assert s4.R.map_ok
    c.get("/init")  # Restart 를 한 번 더 눌러도 유지
    assert s4.R.map_ok
    send(every[:55])  # 다른 맵을 열면 다시 막힘
    c.get("/init")
    assert not s4.R.map_ok


@pytest.mark.parametrize("delay", [0.10, 0.25, 0.35, 0.55])
@pytest.mark.parametrize("name", list(ROUTES))
def test_no_weaving_whatever_the_delay(name, delay):
    """첫 시뮬레이터 주행에서 핸들이 매 틱 좌우로 떨었음: 명령 지연이 예상과 달라도 안 떨어야 함"""
    r = d.simulate(name, heading=320, route=ROUTES[name], delay=delay)
    assert r["arrived"] and r["guard_stops"] == 0
    assert r["flips"] == 0
    if delay <= 0.4:  # 실측 약 0.1. 한 틱 내내 안 먹으면 출발 때 4 m 까지 벗어남 (안 떨고 안 멈춤)
        assert r["max_dev"] < 2.5
    assert r["min_clear"] > 1.8
