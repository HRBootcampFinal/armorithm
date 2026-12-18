"""셀43-12: M4-4 시야와 시나리오 검사"""

# ruff: noqa: E402
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀


import numpy as np
import pytest

from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import scenario as sn
from tank_autonomy.decide.planning.m4 import sight as si


class Flat:
    def heights(self, xs, zs):
        return np.zeros(len(xs))

    def height(self, x, z):
        return 0.0


@pytest.fixture
def flat():
    s = si.Sight()
    s.T = Flat()
    return s


def test_low_wall_does_not_block_and_tall_one_does(flat):
    flat.B = np.array([[49, 51, -10, 10, 1.5]], float)
    assert flat.clear((0, 0), (100, 0))
    flat.B[0, 4] = 3.0
    assert not flat.clear((0, 0), (100, 0))
    assert flat.clear((0, 20), (100, 20))


def test_hill_blocks(flat):
    class Hill(Flat):
        def heights(self, xs, zs):
            return np.where(np.abs(xs - 50) < 5, 6.0, 0.0)

    flat.T, flat.B = Hill(), np.zeros((0, 5))
    assert flat.why_hidden((0, 0), (100, 0)) == "지형"


def test_detection_needs_range_and_front(flat):
    flat.B = np.zeros((0, 5))
    assert flat.detect((0, 0), 0, (0, 140))
    assert not flat.detect((0, 0), 0, (0, 160))  # 150 m 밖
    assert not flat.detect((0, 0), 180, (0, 140))  # 뒤
    assert flat.detect((0, 0), 20, (0, 100)) and not flat.detect((0, 0), 28, (0, 100))  # 화면 ±24°


def test_detect_needs_whole_turret(flat):
    """셀44-11: 일부만 보이거나(B1 능선) 모서리에 딱 붙어 있으면(A5 집) 발견이 아님"""

    def wall(x0, x1, top):
        flat.B = np.array([[x0, x1, 49.0, 51.0, flat.T.height(0, 0) + top]])
        return flat.detect((0, 0), 0, (0, 100))

    assert not wall(0.5, 10, 8)  # 오른쪽 절반이 가려짐
    assert not wall(1.0, 10, 8)  # 다 보이지만 모서리를 스침
    assert wall(4, 10, 8)  # 옆으로 충분히 나옴
    flat.B = np.array([[-10, 10, 49.0, 51.0, flat.T.height(0, 0) + 2.1]])
    assert flat.mutual((0, 0), (0, 100)) and not flat.detect((0, 0), 0, (0, 100))  # 꼭대기만 보임
    assert flat.mutual((0, 0), (0, 140))


SC = sn.load()
TL, S = sn.Timeline(), si.Sight()


def test_both_kinds_exist():
    assert {s["kind"] for s in SC.values()} == {"A", "B"}


@pytest.mark.parametrize("name", sorted(SC))
def test_scenario_meets_requirements(name):
    """세 가지 지연 모두: 숨어 있다가, 150 m 안, 앞쪽에서, 정해진 종류(A 장애물 / B 지형)로 나옴"""
    ok, info = sn.check(SC[name], TL, S)
    assert ok, info


def test_enemy_keeps_seeing_us_after_we_pass_it(flat, monkeypatch):
    """발견은 우리 화면 안에서만. 하지만 적은 드러난 순간부터 우리를 보고, 그 뒤에는 우리가 지나쳐서 적이 우리 뒤에 있어도 우리를 봄"""
    import experiments.planning.m4.sim_stage5 as s5

    s5.setup("A2")
    flat.B = np.zeros((0, 5))
    monkeypatch.setattr(s5, "SIGHT", flat)
    R = s5.R
    R.pos, R.heading = (100.0, 100.0), 180.0
    R.sense(1.0, {"x": 100.0, "z": 160.0})
    assert R.found is None and not R.in_camera  # 적이 우리 뒤 = 우리는 모름
    assert R.visible  # 하지만 드러나 있으니 적은 우리를 봄 (우리에게 불리하게)
    R.heading = 0.0
    R.sense(2.0, {"x": 100.0, "z": 160.0})
    assert R.visible and R.found is not None
    R.pos = (100.0, 220.0)  # 적을 지나침
    R.sense(3.0, {"x": 100.0, "z": 160.0})
    assert R.visible


def test_versus_mode_frozen_info_is_ignored():
    """Versus 모드: /info 는 고정값. 우리 상태는 /get_action 에서만 나와야 함"""
    import experiments.planning.m4.sim_stage5 as s5

    s5.setup("A5")
    c = s5.app.test_client()
    c.post(
        "/info",
        json={
            "time": 1.0,
            "playerPos": {"x": 59.3, "z": 27.2},
            "playerBodyX": 0.0,
            "playerSpeed": 0.0,
        },
    )
    assert s5.R.pos is None
    c.post(
        "/get_action",
        json={"position": {"x": 279.0, "y": 8.0, "z": 19.0}, "turret": {"x": 317.0, "y": 0.0}},
    )
    assert s5.R.pos == (279.0, 19.0) and s5.R.heading == 317.0


def test_pose_speed_and_heading_offset():
    """위치 변화로 속도, 포탑 각도로 차체 방향. 포탑이 차체와 10° 어긋나 있어도 달리면서 맞춰짐"""
    from experiments.planning.m4.sim_stage5 import Pose

    p, car = Pose(), d.Physics(100.0, 100.0, heading=30.0)
    for i in range(40):
        p.update({"position": {"x": car.x, "z": car.z}, "turret": {"x": car.h - 10}}, i * 0.55)
        car.run(("W", 0.4, "", 0.0), 0.55)
    assert abs(d.adiff(p.heading, 30.0)) < 1.5
    assert abs(p.speed - 0.4 * d.V_MAX) < 1.0


# ---------------- 셀44-15 ----------------
@pytest.mark.parametrize("name", sorted(SC))
def test_scenario_is_set_up_unfavorable(name):
    """고정 시나리오는 모두: 처음 보는 순간 적 포신이 우리보다 먼저 겨눔 (불리하게 만들어 놓은 상황)"""
    sc = SC[name]
    r = sn.play(sc, TL, S, 1.0)
    heading = float(TL.heading[int(abs(TL.t - r["t"]).argmin())])
    assert aim.judge(S.T, r["us"], (heading, 0.0), r["enemy"], sc["gun"])["unfavorable"]


# ---------------- 셀44-16 ----------------
@pytest.mark.parametrize("name", sorted(SC))
def test_enemy_can_stand_and_drive_there(name):
    """적 자리·길이 완만하고, 처음 포신 각도가 한계에 걸리지 않음 (실제 A1: 20° 경사에서 적이 출발을 못 함)"""
    sc = SC[name]
    assert sn.steady(sc, S.T)
    lo, hi = S.T.pitch_limits(*sc["spot"], sc["gun"][0])
    assert lo + sn.PITCH_ROOM <= sc["gun"][1] <= hi - sn.PITCH_ROOM
