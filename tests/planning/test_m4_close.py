# 셀45-4, 45-5: 실제 R16 ~ R20 에서 나온 문제 (적 옆을 지나감, 맵 밖으로 나감, 크게 돌아감)
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀

from types import SimpleNamespace

import numpy as np
import pytest

from experiments.planning.m4 import explain
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import evade as ev

W = ("W", 1.0, "", 0.0)
# 실제로 발견한 순간: (우리 자리, 방향, 속도), 적 (x, z, 포신 좌우, 위아래)
REAL = {
    "R16": ((162.95, 168.48), 301.7, 19.2, (113.5, 198.4, 131.9, -0.2)),
    "R17": ((81.2, 226.1), 307.5, 19.3, (26.2, 273.9, 120.3, 3.6)),
    "R18": ((128.3, 258.4), 268.6, 17.8, (49.6, 262.5, 103.5, -2.1)),
    "R19": ((105.3, 258.4), 271.2, 16.0, (40.8, 264.8, 105.9, -1.4)),
    "R20": ((87.8, 241.5), 296.2, 19.3, (40.4, 270.2, 135.0, 1.8)),
}


@pytest.fixture(scope="module")
def E():
    e = ev.Evader()
    e.warm()
    return e


@pytest.fixture(scope="module")
def plans(E):
    """실제 순간마다: (준비, 판단, 고른 길의 자취)"""
    out = {}
    for n, (p, h, v, e) in REAL.items():
        obs = SimpleNamespace(x=e[0], z=e[1], yaw=e[2], pitch=e[3], body=None)
        prep = E.prepare({"pos": p, "heading": h, "speed": v, "last": W})
        o = E.decide(prep, obs)
        run = next(np.array([q[1:3] for q in s]) for r, _, s in prep["items"] if r is o["best"])
        out[n] = (prep, o, run, obs)
    return out


@pytest.mark.parametrize("name", sorted(REAL))
def test_stays_inside_the_map_and_hides(plans, name):
    """어느 길이든 맵 끝에서 차체(반 길이 3.5)가 안 나가고, 서면 가려짐"""
    _, o, run, _ = plans[name]
    assert o["best"].rank == 0
    assert run.min() > 3.5 and run.max() < 296.5


def test_real_r16_does_not_drive_past_the_enemy(plans):
    """실제 R16 은 적 11 m 옆을 지나감"""
    _, _o, run, obs = plans["R16"]
    assert np.hypot(run[:, 0] - obs.x, run[:, 1] - obs.z).min() > 20


def test_passing_close_costs_more():
    near, far = (
        ev.Result(2, 0, pass_near=10.0, t_arrive=14.0),
        ev.Result(2, 0, pass_near=ev.CLOSE, t_arrive=14.0),
    )
    assert near.cost_s - far.cost_s == pytest.approx(ev.CLOSE_W * (ev.CLOSE - 10))


def test_quick_pass_keeps_every_checkpoint(E, plans):
    """셀45-5: 후보를 먼저 걸러도 진지마다 하나 이상은 끝까지 비교"""
    for prep, o, *_ in plans.values():
        assert {r.cp for r in o["results"]} == {r.cp for r, *_ in prep["items"]}


def test_reason_mentions_passing_close():
    near = explain.entry(
        ev.Result(
            1,
            0,
            arrived=True,
            t_arrive=14.0,
            end_hidden=True,
            pass_near=5.0,
            near=100.0,
            min_clear=5,
            hull_gap=3,
        )
    )
    best = explain.entry(
        ev.Result(
            2,
            0,
            arrived=True,
            t_arrive=15.0,
            end_hidden=True,
            pass_near=45.0,
            near=100.0,
            min_clear=5,
            hull_gap=3,
        )
    )
    assert "접근" in explain.why(near, best)


def test_shot_risk_is_in_the_score():
    """셀45-6: 실제 R16 은 쏠 확률 100% 인 1번과 65% 인 2번이 같은 점수였음"""
    a, b = ev.Result(1, 0, t_arrive=14.0, risk=1.0), ev.Result(2, 0, t_arrive=14.0, risk=0.2)
    assert a.cost_s - b.cost_s == pytest.approx(ev.RISK_W * 0.8)
    assert "쏠 확률" in "\n".join(
        explain.lines(
            {"t": 1.0, "ms": 1, "obs": {"x": 0, "z": 0, "yaw": 0, "pitch": 0}},
            [
                dict(
                    explain.entry(
                        ev.Result(
                            2,
                            0,
                            arrived=True,
                            t_arrive=14.0,
                            end_hidden=True,
                            pass_near=45.0,
                            near=100.0,
                            min_clear=5,
                            hull_gap=3,
                        )
                    )
                )
            ],
        )
    )


def _run6(monkeypatch):
    from experiments.planning.m4 import sim_stage5 as s5
    from experiments.planning.m4 import sim_stage6 as s6

    s6.setup("A2", "evade")
    R = s5.R
    R.pos, R.cp, R.route_now = (100.0, 100.0), {"id": 1}, s5.ROUTE
    R.decision = {"switches": []}
    obs = SimpleNamespace(x=0.0, z=0.0, yaw=0.0, pitch=0.0)

    def mk(cp, t, **k):
        return ev.Result(
            cp,
            0,
            arrived=True,
            t_arrive=t,
            end_hidden=True,
            near=100.0,
            min_clear=5,
            hull_gap=3,
            soon_gap=9,
            pass_near=50.0,
            t_hidden=1.0,
            **k,
        )

    def go(b, stay):
        return R.apply(
            {"best": b, "stay": stay, "route": s5.ROUTE, "results": [b]},
            {"t": 1.0, "obs": obs, "ms": 1},
        )

    return mk, go


def test_same_refuge_needs_two_better_results_in_a_row(monkeypatch):
    """셀45-6: 같은 진지로 가는 길만 바꾸는 것은 두 번 잇달아 나을 때만. 다른 진지는 바로"""
    mk, go = _run6(monkeypatch)
    assert not go(mk(1, 8.0), mk(1, 20.0))
    assert not go(mk(1, 19.5), mk(1, 20.0))  # 이번에는 낫지 않음 -> 다시 처음부터
    assert not go(mk(1, 8.0), mk(1, 20.0))
    assert go(mk(1, 8.0), mk(1, 20.0))
    assert go(mk(2, 8.0), mk(1, 20.0))


def test_blocked_route_is_changed_at_once(monkeypatch):
    mk, go = _run6(monkeypatch)
    assert go(mk(1, 8.0), mk(1, 20.0, guard_stops=1))


# ---------------- 셀45-7: 실제 R16 (12-19 11:56) 집에 부딪혀 10초 헤맴 ----------------
def noisy(E, route, cp, state, seed):
    """고른 길을 실제처럼 흔들어 달림 (명령이 먹는 시각 0.05 ~ 0.2초, 첫 명령은 계산한 만큼 더 늦게, 틱 간격) -> 자취"""
    rng = np.random.default_rng(seed)
    F = d.Follower(
        route, E.boxes, finish=cp, start="drive", last=state["last"], brake_to_center=True
    )
    car = d.Physics(*state["pos"], heading=state["heading"])
    car.v, old, way, late = state["speed"], state["last"], [], 0.1
    for _ in range(55):
        if F.phase == "done":
            break
        cmd, lag, tick = (
            F.step((car.x, car.z), car.h, car.v),
            rng.uniform(0.05, 0.2) + late,
            float(np.clip(rng.normal(0.6, 0.035), 0.54, 0.72)),
        )
        for k in range(round(tick / 0.05)):
            car.run(old if (k + 0.5) * 0.05 < lag else cmd, 0.05)
            way.append((0.0, car.x, car.z))
        old, late = cmd, 0.0
    return F, way


def test_real_r16_misses_the_house(E):
    state = {
        "pos": (162.45, 168.73),
        "heading": 301.59,
        "speed": 19.59,
        "last": ("W", 1.0, "D", 0.191),
        "late": ev.JUDGE_S,
    }
    obs = SimpleNamespace(x=113.0, z=199.1, yaw=131.8, pitch=0.5, body=None)
    o = E.decide(E.prepare(state), obs)
    b, cp = o["best"], next(c for c in E.places["checkpoints"] if c["id"] == o["best"].cp)
    assert b.rank == 0 and b.pass_near > 20 and b.risk < 0.5
    runs = [noisy(E, o["route"], cp, state, s) for s in range(10)]
    assert sum(E.gap(w) <= 0 or F.guard_stops > 0 for F, w in runs) <= 1


def test_weak_throttle_accelerates_slowly():
    """실제 기록: W 세기 0.3 이면 가속도도 약 1/3"""
    a, b = d.Physics(0, 0), d.Physics(0, 0)
    a.run(("W", 1.0, "", 0.0), 1.0), b.run(("W", 0.3, "", 0.0), 1.0)
    assert b.v == pytest.approx(0.3 * a.v, rel=0.01)


def test_throttle_is_opened_from_standstill():
    assert d.Follower._gas(0.0, 6.0) == 1.0  # 전에는 0.31
    assert d.Follower._gas(6.0, 6.0) == pytest.approx(6.0 / d.V_MAX, abs=0.01)


def test_dodges_before_stopping(E):
    """벽이 앞을 조금 가리면 서지 않고 핸들로 피함"""
    boxes = [d.ob.Obstacle("벽", 1.0, 8.0, 22.0, 26.0)]
    pts = d._resample([(0.0, 0.0), (0.0, 60.0)])
    F = d.Follower(
        d.Route(pts, *d._speeds(pts)),
        boxes,
        finish={"x": 0, "z": 60, "w": 14, "h": 14},
        start="drive",
        last=W,
    )
    cmd = F.step((0.0, 8.0), 0.0, 15.0)
    assert cmd[0] == "W" and cmd[2] == "A" and F.guard_stops == 0


def test_hard_turn_is_held_then_released(E):
    """끝까지 꺾는 길: 정한 방향까지 핸들 최대, 그 뒤에는 길을 따라감"""
    state = {
        "pos": (162.45, 168.73),
        "heading": 301.59,
        "speed": 19.59,
        "last": W,
        "late": ev.JUDGE_S,
    }
    heads = E.hards(state)
    assert heads and all(abs(d.adiff(h, state["heading"])) > 24 for _, h, _, _ in heads)
    cp = E.places["checkpoints"][1]
    rt = next(r for hd in heads if hd[3] < 0 for r in [E.hard_route(hd, cp, 0)] if r is not None)
    F = d.Follower(rt, E.boxes, finish=cp, start="drive", last=W, brake_to_center=True)
    assert F.step(state["pos"], state["heading"], 19.5)[2:] == ("A", 1.0)
    F.step(state["pos"], rt.hold[1], 19.5)
    assert F.hold is None


def test_later_scrape_alone_does_not_change_the_refuge():
    """모의 R111: 나중에 스칠 위험만으로 2번 -> 1번 -> 2번"""

    def q(cp, gap, soon):
        return ev.Result(
            cp,
            0,
            arrived=True,
            t_arrive=14.0,
            end_hidden=True,
            near=120.0,
            min_clear=3.0,
            hull_gap=gap,
            soon_gap=soon,
        )

    assert not ev.worth_switching(q(1, 3.0, 5.0), q(2, 0.0, 5.0), 4.0)
    assert ev.worth_switching(q(1, 3.0, 5.0), q(2, 0.0, 0.0), 4.0)  # 곧 닿으면 바꿈


def test_pushing_a_wall_makes_a_new_route(monkeypatch):
    """실제 R16: 부딪힌 뒤 벽을 밀며 서 있었음 -> 몇 틱 안 나아가면 길을 새로"""
    from experiments.planning.m4 import sim_stage5 as s5
    from experiments.planning.m4 import sim_stage6 as s6

    s6.setup("A2", "evade")
    R, asked = s5.R, []
    pts = d._resample([(100.0, 100.0), (100.0, 160.0)])
    R.map_ok, R.phase, R.t0, R.t = True, "주행", 0.0, 5.0
    R.pos, R.heading, R.speed, R.cp = (
        (100.0, 100.0),
        0.0,
        0.0,
        {"id": 1, "x": 100, "z": 160, "w": 14, "h": 14},
    )
    R.route_now = d.Route(pts, *d._speeds(pts))
    R.f = d.Follower(R.route_now, [], finish=R.cp, start="drive", last=W, brake_to_center=True)
    monkeypatch.setattr(s5, "enemy_state", lambda: None)
    monkeypatch.setattr(R, "save_live", lambda e: None)
    R.pose.view, R.pose.gun_pitch = 0.0, 0.0
    monkeypatch.setattr(R, "think", lambda *a, **k: asked.append(k))
    for _ in range(s6.PUSH + 2):
        R.act()
        R.t += d.TICK
    assert asked and asked[0] == {"stuck": True}


def test_leaves_a_rock_it_is_touching(E):
    """바위에 붙어 선 자리에서는 바위를 스치지 않고 멀어지는 길을 고름 (모의 B7016: 같은 바위를 계속 밂)"""
    obs = SimpleNamespace(x=70.0, z=230.0, yaw=180.0, pitch=0.0, body=None)
    for h in (90.0, 270.0):
        b = E.decide(
            E.prepare(
                {"pos": (39.6, 189.2), "heading": h, "speed": 0.0, "last": ("STOP", 1.0, "", 0.0)}
            ),
            obs,
        )["best"]
        assert b.arrived and b.hull_gap > ev.HULL_GAP


def test_narrow_gap_costs_more():
    a, b = (
        explain.entry(
            ev.Result(
                1,
                0,
                arrived=True,
                t_arrive=14.0,
                end_hidden=True,
                pass_near=45.0,
                near=100.0,
                min_clear=5,
                hull_gap=g,
            )
        )
        for g in (0.5, 3.0)
    )
    assert a["cost_s"] - b["cost_s"] == pytest.approx(ev.GAP_W * (ev.GAP_OK - 0.5), abs=0.11)
    assert "부딪힐" in explain.why(a, b)
