# 셀44-6: M4-5 시험 (진지로 피하는 판단)
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀


from types import SimpleNamespace

import numpy as np
import pytest

from experiments.planning.truth.enemy_state import from_enemy_state
from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import evade as ev
from tank_autonomy.decide.planning.m4 import perception as pc
from tank_autonomy.decide.planning.m4 import scenario as sn

pytestmark = pytest.mark.filterwarnings("ignore")


@pytest.fixture(scope="module")
def E():
    e = ev.Evader()
    e.warm()
    return e


@pytest.fixture(scope="module")
def case(E):
    """시나리오 A5: 발견 순간의 (우리 상태, 인식 결과)"""
    tl, S = sn.Timeline(), sn.load()
    ok, info = sn.check(S["A5"], tl, E.S)
    assert ok
    k = int(min(range(len(tl.t)), key=lambda i: abs(tl.t[i] - info["t"])))
    en = info["enemy"]
    obs = pc.Observation(en[0], en[1], d.bearing(S["A5"]["spot"], S["A5"]["goal"]), 0.0)
    state = {
        "pos": tuple(info["us"]),
        "heading": float(tl.heading[k]),
        "speed": 15.0,
        "last": ("W", 1.0, "", 0.0),
    }
    return state, obs


def test_perception_only_gets_gun_and_position():
    """판단 입력은 위치 + 포신 좌우·위아래뿐 (적 서버 /state 의 나머지는 못 씀)"""
    o = from_enemy_state(
        {"x": 1, "z": 2, "turret_yaw": 370, "turret_pitch": 3.5, "shots": [1], "phase": "조준"}
    )
    assert (o.x, o.z, o.yaw, o.pitch) == (1.0, 2.0, 10.0, 3.5)
    assert from_enemy_state({"x": None}) is None


@pytest.mark.parametrize("cp_id", [1, 2, 3, 4])
@pytest.mark.parametrize("speed", [8.0, 15.0, 19.0])
def test_stops_inside_every_circle(E, cp_id, speed):
    """어느 진지든, 달리다 갈아타도 '원 안에 서서' 끝남 (진지 1 은 21 x 5 m 라 제일 까다로움)"""
    cp = next(c for c in E.places["checkpoints"] if c["id"] == cp_id)
    start = (
        max(10.0, cp["x"] - 60),
        max(10.0, cp["z"] - 40),
    )  # 맵 밖에서 출발하지 않게 (셀45-5: 맵 끝은 벽)
    for entry, _ in E.targets(cp):
        rt = E.route(start, d.bearing(start, (cp["x"], cp["z"])), speed, cp, entry)
        if rt is None:
            continue
        F = d.Follower(
            rt, E.boxes, finish=cp, start="drive", last=("W", 1.0, "", 0.0), brake_to_center=True
        )
        car = d.Physics(*start, heading=d.bearing(start, (cp["x"], cp["z"])))
        car.v = speed
        applied, t = ("W", 1.0, "", 0.0), 0.0
        while t < 40 and F.phase != "done":
            cmd = F.step((car.x, car.z), car.h, car.v)
            for k in range(d.SUB):
                car.run(applied if (k + 0.5) * d.TICK / d.SUB < d.LAG_REAL else cmd, d.TICK / d.SUB)
            applied, t = cmd, t + d.TICK
        assert F.phase == "done", (cp_id, entry, speed)
        assert F._inside_finish((car.x, car.z)), (cp_id, entry, speed, car.x, car.z)


def test_plan_is_fast_and_returns_route(E, case):
    state, obs = case
    out = E.plan(state, obs)
    assert out["best"] is not None and out["route"] is not None
    assert out["ms"] < 1500


def test_plan_ignores_enemy_ground_truth(E, case):
    """같은 인식 결과면 적 서버의 다른 값은 상관없이 같은 결론 (판단은 Observation 만 봄)"""
    state, obs = case
    a = E.plan(state, obs)["best"]
    b = E.plan(dict(state), pc.Observation(obs.x, obs.z, obs.yaw, obs.pitch))["best"]
    assert (a.cp, a.entry) == (b.cp, b.entry)


def test_checkpoint_on_enemy_side_is_not_safe(E, case):
    """적에게 보이는 자리에 서는 진지는 안전으로 안 침 (요구: 적과 같은 쪽 진지 제외)"""
    state, obs = case
    for r in E.plan(state, obs)["results"]:
        if r.safe:
            sx, sz = r.stop
            assert not E.S.clear((sx, sz), (obs.x, obs.z))


def test_follower_unchanged_by_default():
    """M4-3 주행은 옵션을 안 켜면 그대로 (brake_to_center 기본 False)"""
    r = d.simulate("mid", heading=320)
    assert r["arrived"] and r["stops_mid"] == 0


# ---------------- 셀44-8 ----------------
def test_clear_many_same_as_clear(E):
    """한꺼번에 계산한 시야 = 하나씩 계산한 시야"""
    g = np.random.default_rng(0)
    for _ in range(10):
        b, P = tuple(g.uniform(5, 295, 2)), g.uniform(5, 295, (30, 2))
        assert E.S.clear_many(P, b).tolist() == [E.S.clear(tuple(p), b) for p in P]


def test_unfavorable_is_who_aims_first(E):
    """셀44-15: 포신으로 판정. 적이 먼저 겨누면 불리, 우리가 먼저면 아님, 적이 못 겨누는 각이면 아님"""
    flat = SimpleNamespace(need_pitch=lambda a, b: 0.0, pitch_limits=lambda x, z, az: (-5.0, 10.0))
    us, en = (0.0, 0.0), (0.0, 100.0)  # 적은 북쪽 -> 적은 남(180°), 우리는 북(0°)을 봐야 함
    assert aim.judge(flat, us, (20.0, 0.0), en, (185.0, 0.0))["unfavorable"]
    assert not aim.judge(flat, us, (5.0, 0.0), en, (90.0, 0.0))["unfavorable"]
    assert aim.aim_time(flat, en, 180.0, 7.0, us) == 2.0  # 좌우는 맞아도 위아래 7° 를 내리는 데 2초
    flat.pitch_limits = lambda x, z, az: (3.0, 18.0)
    assert not aim.judge(flat, us, (90.0, 0.0), en, (180.0, 0.0))["unfavorable"]


def test_target_behind_turns_not_straight(E):
    """바로 뒤쪽 진지: 핸들을 최대로 (전에는 sin(180°) = 0 이라 맵 밖으로 직진)"""
    rt = d.Route(
        np.c_[np.full(80, 150.0), np.linspace(150, 70, 80)],
        np.linspace(0, 80, 80),
        np.full(80, 19.3),
    )
    cmd = d.Follower(rt, [], finish=E.places["checkpoints"][0], start="drive").step(
        (150.0, 150.0), 0.5, 15.0
    )
    assert cmd[2] in ("A", "D") and cmd[3] == 1.0


# ---------------- 셀44-13 ----------------
def test_fastest_refuge_when_nothing_is_safe():
    """안전한 곳이 없으면 쏠 확률이 아니라 '피신할 수 있는 곳 중 가장 빨리 닿는 곳'. 안전한 곳이 있으면 그중 가장 빠른 곳"""

    def r(cp, t, risk, hidden=True, safe=False, ok=True):
        return ev.Result(
            cp,
            0,
            arrived=True,
            t_arrive=t,
            end_hidden=hidden,
            risk=risk,
            min_clear=3.0 if ok else 0.5,
            n_safe=int(safe),
            margin=0.0,
        )

    def best(*rs):
        return min(rs, key=lambda x: x.key()).cp

    assert best(r(1, 20, 0.3), r(2, 12, 0.9)) == 2
    assert best(r(1, 20, 0.3), r(2, 12, 0.9, hidden=False)) == 1  # 서도 보이는 곳은 피신이 아님
    assert best(r(1, 20, 0.3), r(2, 12, 0.9, ok=False)) == 1  # 장애물에 걸리는 길
    assert best(r(1, 20, 0.0, safe=True), r(2, 12, 0.9)) == 1


def test_shell_speed_is_logged(tmp_path):
    from experiments.planning.m4.enemy_m4 import log_shell

    st = {
        "pos": (100.0, 100.0),
        "blue": {"x": 100.0, "z": 200.0},
        "shots": [{"t": 10.0, "blue_pos": [100, 198], "yaw": 0.0, "pitch": 0.0}],
        "bullets": [{"t": 10.6, "data": {"hit": "x", "x": 100.0, "y": 2.0, "z": 200.0}}],
    }
    et = SimpleNamespace(st=st, get_terrain=lambda: SimpleNamespace(height=lambda x, z: 0.0))
    assert abs(log_shell(et, "A1", tmp_path / "s.csv") - 200) < 1  # 100 m / (0.6 - 0.1)초
    assert len((tmp_path / "s.csv").read_text(encoding="utf-8-sig").splitlines()) == 2
    st["bullets"][0]["data"] = {}
    assert log_shell(et, "A1", tmp_path / "s.csv") is None


# ---------------- 셀44-18 ----------------
def _r(cp, t, hidden=True, near=100.0, ok=True, safe=False):
    return ev.Result(
        cp,
        0,
        arrived=True,
        t_arrive=t,
        end_hidden=hidden,
        near=near,
        guard_stops=0 if ok else 1,
        min_clear=5.0,
        n_safe=int(safe),
        margin=1.0 if safe else -1.0,
    )


def test_refuge_next_to_enemy_is_last_choice():
    """실제 B1: 안 보여도 적과 36 m 인 진지보다 먼 진지. 먼 곳이 없으면 가까운 곳이라도"""

    def best(*rs):
        return min(rs, key=lambda q: q.key()).cp

    assert best(_r(3, 5, near=36), _r(4, 11, near=93)) == 4
    assert best(_r(3, 5, near=36, safe=True), _r(4, 11, near=93)) == 4
    assert best(_r(3, 5, near=36), _r(4, 11, hidden=False)) == 3


def test_never_prefers_visible_checkpoint():
    """실제 B5: 2번 진지 길이 빠듯하다고, 서면 보이는 1번 진지로 가다가 맞음"""
    assert min(_r(1, 12, hidden=False), _r(2, 27, ok=False), key=lambda q: q.key()).cp == 2


def test_real_b5_spot_has_refuge(E):
    """실제 B5 첫 판에서 발견한 자리: 조금씩 달라도 숨을 수 있는 진지로 가는 길이 있어야 함"""
    o = pc.Observation(28.8, 263.2, 97.3, 3.6, 54.4)
    for dx in (-4, 0, 4):
        out = E.plan(
            {
                "pos": (65.0 + dx * 0.5, 224.7 - dx * 0.87),
                "heading": 330.0,
                "speed": 15.0,
                "last": ("W", 1.0, "", 0.0),
            },
            o,
        )
        assert out["best"].rank == 0 and out["best"].cp == 2


def test_enemy_prepares_after_slide_without_print_hook():
    """발사 모드에서 적이 자리에서 밀려도 적 서버가 죽지 않음 (et.print 가 없던 오류)"""
    from experiments.planning.m4.enemy_m4 import steady

    et = SimpleNamespace(
        _drive=lambda p: "drive",
        _ready=lambda: "go",
        _reply=lambda c: c,
        SPOT=(0.0, 0.0),
        st={"speed": 0.0, "phase": "이동"},
    )
    steady(et)
    assert et._drive((4.0, 0.0)) == "STOP" and et.st["phase"] == "차체"


def test_explain_names_the_reason_for_each_checkpoint():
    """터미널 판단 이유: 실제 B1 처럼 3번은 가까워서, 1번은 늦어서 밀리고 4번이 선택됨"""
    from experiments.planning.m4 import explain

    rs = sorted(
        [_r(3, 5, near=36), _r(4, 11, near=93), _r(1, 21, near=157), _r(2, 10, hidden=False)],
        key=lambda q: q.key(),
    )
    text = explain.lines(
        {"t": 10.0, "ms": 60, "obs": {"x": 1, "z": 2, "yaw": 3, "pitch": 4}}, explain.per_cp(rs)
    )
    row = {i: next(x for x in text if x.strip().startswith(f"{i}번:")) for i in (1, 2, 3, 4)}
    assert (
        "선택" in row[4]
        and "너무 가까움" in row[3]
        and "점수가 10.0 더 나쁨" in row[1]
        and "도착" in row[1]
        and "적에게 보임" in row[2]
    )


# ---------------- 셀44-19 ----------------
def test_real_b5_turns_short_not_past_enemy(E):
    """실제 B5 (15:29): 적 22 m 앞을 크게 돌아 3번(28초)으로 갔음 -> 짧게 돌아 2번. 방향이 조금 틀어져도 같음"""
    o = pc.Observation(28.3, 262.6, 95.9, 3.2, 54.4)
    for dh in (-3, 0, 3):
        b = E.plan(
            {
                "pos": (64.93, 225.07),
                "heading": 325.96 + dh,
                "speed": 19.22,
                "last": ("W", 1.0, "A", 0.3),
            },
            o,
        )["best"]
        assert b.cp == 2 and b.rank == 0 and b.t_arrive < 18 and b.exposed_s < 6


def test_route_keeps_away_from_rocks_of_cp4(E):
    """실제 B1 (15:25): 4번 진지 바위 2.4 m 옆을 지나다 17번 부딪힘 -> 바위 옆에서 4.5 m 넘게"""
    cp = next(c for c in E.places["checkpoints"] if c["id"] == 4)
    for rt in E.routes((224.5, 59.2), 310.0, 15.0, cp, 0):
        by = np.array([q for q in rt.pts if 149 < q[0] < 157 and q[1] < 40])
        assert len(by) and d.clearance_min(by, E.boxes) > 4.5


def test_hull_corner_is_checked(E):
    """중심은 2.4 m 떨어져도 돌아가는 차체 모서리는 닿을 수 있음"""
    o = E.boxes[0]
    x, z = (o.x_min + o.x_max) / 2, o.z_min - 2.4
    along = [(0, x + k * 0.2, z) for k in range(-5, 6)]
    one = SimpleNamespace(boxes=[o])  # 옆 장애물은 빼고 하나만
    assert ev.Evader.gap(one, along) == pytest.approx(0.6, abs=0.05)
    assert ev.Evader.gap(one, [(0, x, z - 1 + k * 0.1) for k in range(11)]) == 0.0


def test_fast_checks_match_slow_ones(E):
    """빠르게 바꾼 거리 검사가 원래 계산과 같은 답"""
    hit = d.near_box(E.boxes, 1.6)
    for p in np.random.default_rng(3).uniform(0, 300, (3000, 2)):
        assert hit(p) == (d.clearance(p, E.boxes) < 1.6)


def test_explain_says_why_it_switched():
    from experiments.planning.m4 import explain

    assert "보이게 됨" in explain.switched(explain.entry(_r(3, 5, hidden=False)), None)
    assert "멈춰서" in explain.switched(None, None, stuck=True)


# ---------------- 셀44-21 ----------------
def test_bumps_do_not_hide_an_unfavorable_meeting(E):
    """실제 A4 (16:30): 적이 3° 만 돌면 우리를 겨누는데, 덜컹여 포신이 6° 내려간 순간이라 '불리하지 않음' -> 1.8초 늦음"""
    T = E.S.T if hasattr(E, "S") else E.sight.T
    j = aim.judge(T, (184.6, 96.3), (315.0, 1.2), (92.4, 147.4), (121.0, -10.7))
    assert j["t_enemy"] > j["t_ours"] and j["unfavorable"]
    assert not aim.judge(T, (184.6, 96.3), (299.0, 0.0), (92.4, 147.4), (30.0, -5.0))[
        "unfavorable"
    ]  # 적이 딴 데를 보고 있으면 그대로 유리


def test_old_preparation_is_reused(E):
    """계산이 늦어도 한 틱 지난 준비로 바로 진지를 고름 (새로 준비하는 것보다 훨씬 빠름)"""
    s = {"pos": (182.0, 99.2), "heading": 310.0, "speed": 7.1, "last": ("W", 0.4, "", 0.0)}
    prep = E.prepare(s)
    now = {k: v for k, v in E.ahead(s, s["last"]).items() if k not in ("pre", "t0")}
    out = E.decide(E.renew(prep, now), pc.Observation(88.6, 144.3, 121.0, -7.7, 228.1))
    assert out["best"] is not None and out["best"].rank <= 1 and out["best"].exposed_s < 9


def test_scraping_route_is_a_penalty_not_a_ban():
    """스칠 수 있는 길은 벌점만: 노출이 22초 더 긴 길보다는 낫고 (셀45-7: 여유 0 이면 8 + 16초), 비슷하면 안 스치는 길"""
    a = ev.Result(
        1,
        0,
        arrived=True,
        t_arrive=20.0,
        end_hidden=True,
        near=120.0,
        min_clear=2.8,
        hull_gap=0.0,
        exposed_s=6.0,
    )
    b = ev.Result(
        4,
        0,
        arrived=True,
        t_arrive=23.0,
        end_hidden=True,
        near=120.0,
        min_clear=4.0,
        hull_gap=2.0,
        exposed_s=28.0,
    )
    c = ev.Result(
        2,
        0,
        arrived=True,
        t_arrive=22.0,
        end_hidden=True,
        near=120.0,
        min_clear=4.0,
        hull_gap=2.0,
        exposed_s=6.0,
    )
    assert a.risky and a.rank == 0 and a.cost_s < b.cost_s and c.cost_s < a.cost_s
    assert (
        ev.Result(
            1,
            0,
            arrived=True,
            t_arrive=20.0,
            end_hidden=True,
            near=120.0,
            min_clear=2.8,
            guard_stops=1,
        ).rank
        == 2
    )


def test_explain_prints_the_verdict_line():
    from experiments.planning.m4 import explain

    rec = {"t": 10.0, "ms": 60, "obs": {"x": 1, "z": 2, "yaw": 3, "pitch": 4}}
    text = "\n".join(
        explain.lines(
            rec,
            explain.per_cp([_r(4, 11, near=93)]),
            {"t_enemy": 1.1, "t_best": 0.1, "t_ours": 0.4, "unfavorable": True},
            100.0,
        )
    )
    assert "덜컹임이 가라앉으면 0.1초" in text and "불리 -> 진지로 피함" in text


# ---------------- 셀44-22 ----------------
def test_same_refuge_is_not_rerouted_only_to_avoid_a_scrape():
    """실제 A4 (17:45): 도착·노출이 같은 1번 길로 벽 앞에서 바꾸다가 벽에 닿음"""

    def q(cp, t, exposed, gap, soon=1.4):
        return ev.Result(
            cp,
            0,
            arrived=True,
            t_arrive=t,
            end_hidden=True,
            near=120.0,
            min_clear=3.0,
            hull_gap=gap,
            exposed_s=exposed,
            soon_gap=soon,
        )

    stay = q(1, 13.2, 0.8, 0.0)
    assert stay.risky
    assert not ev.worth_switching(
        q(1, 13.2, 0.8, 1.4), stay, 4.0
    )  # 같은 진지, 바로 앞에 벽 -> 그대로
    assert ev.worth_switching(
        q(1, 13.2, 0.8, 1.4, 6.0), stay, 4.0
    )  # 트인 곳이면 미리 바꿔서 나중에 안 스침
    assert ev.worth_switching(
        q(1, 10.0, 0.0, 0.0), q(1, 14.0, 5.0, 0.0), 4.0
    )  # 같은 진지라도 정말 빨라지면 바꿈
    assert ev.worth_switching(
        q(4, 13.2, 0.8, 1.4), q(1, 13.2, 0.8, 0.0, 0.0), 4.0
    )  # 다른 진지로는 곧 닿을 때 바꿈 (셀45-7)
