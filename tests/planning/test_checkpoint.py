# ============================================================
# 셀18: tests/planning/test_checkpoint.py
#  - M2 진지 찾기 자동 테스트
#  - 함정 지도 + 지도 곳곳 출발 위치 + 이상한 상황(진지 덮임/없음/갇힘) + 판단 시간 + 위험 구역 신호
#  - 실행: uv run pytest tests/planning
# ============================================================
import time

import pytest

from experiments.planning.m2.run_checkpoint import drive_until_danger
from tank_autonomy.decide.planning.common.config import MAPS_DIR
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import (
    Checkpoint,
    DangerZone,
    MapData,
    Obstacle,
    load_map,
)
from tank_autonomy.decide.planning.m2.checkpoint import (
    choose_by_straight,
    choose_nearest,
    judge,
    oracle,
    usable_checkpoints,
)

TRAP_MAP = MAPS_DIR / "test_map_05_checkpoint.json"
SIGNAL_POS = (107.2, 54.9)  # 5단계 가상 주행에서 나온 위험 신호 지점


@pytest.fixture(scope="module")
def trap():
    """함정 지도와 격자 (여러 테스트가 같이 씀)"""
    m = load_map(TRAP_MAP)
    return m, build_grid(m)


def small_map(obstacles=(), checkpoints=(), start=(10, 50)):
    """테스트용 100x100 지도 (안전 여유 0)"""
    m = MapData(
        name="t",
        map_size=100,
        start=start,
        goal=(90, 50),
        obstacles=list(obstacles),
        checkpoints=list(checkpoints),
    )
    return m, build_grid(m, cell=1.0, inflate=0.0, edge=0.0)


# ---------------- 1. 함정 지도: 직선 기준은 틀리고 우리 방법은 맞음 ----------------
def test_trap_signal_point(trap):
    m, g = trap
    ch = choose_nearest(g, SIGNAL_POS, m.checkpoints)
    assert ch.found
    assert ch.checkpoint.id == "CP_B"  # 우리 방법 = 정답
    assert choose_by_straight(SIGNAL_POS, m.checkpoints).id == "CP_A"  # 자로 재면 함정에 걸림
    ok, msg = judge(ch, oracle(g, SIGNAL_POS, m.checkpoints))
    assert ok, msg


# ---------------- 2. 지도 곳곳에서 출발해도 항상 정답 ----------------
def test_many_positions_match_oracle(trap):
    m, g = trap
    checked, fails = 0, []
    for x in range(25, 300, 50):
        for z in range(25, 300, 50):
            p = (float(x), float(z))
            if g.is_blocked_pos(p):
                continue  # 장애물(+여유) 안은 출발할 수 없으니 건너뜀
            ch = choose_nearest(g, p, m.checkpoints)
            ok, msg = judge(ch, oracle(g, p, m.checkpoints))
            checked += 1
            if not ok:
                fails.append(f"{p}: {msg}")
    assert checked >= 20, f"검사한 위치가 너무 적어요 ({checked}곳)"
    assert not fails, "정답과 다른 위치:\n" + "\n".join(fails)


# ---------------- 3. 장애물에 덮인 진지는 후보에서 빠짐 ----------------
def test_covered_checkpoint_excluded():
    cover = Obstacle("cover", 25, 35, 45, 55)  # CP_X를 통째로 덮는 상자
    cp_x = Checkpoint("CP_X", 30, 50, radius=3)  # 가장 가깝지만 덮임
    cp_y = Checkpoint("CP_Y", 60, 50, radius=3)
    m = MapData(
        name="t", map_size=100, start=(10, 50), goal=(90, 50), obstacles=[cover], checkpoints=[cp_y]
    )  # load_map 검사를 피하려고 직접 구성
    m.checkpoints = [cp_x, cp_y]
    g = build_grid(m, cell=1.0, inflate=0.0, edge=0.0)
    usable = usable_checkpoints(g, m.checkpoints)
    assert [c.id for c in usable] == ["CP_Y"]
    ch = choose_nearest(g, m.start, m.checkpoints)
    assert ch.found and ch.checkpoint.id == "CP_Y"


# ---------------- 4. 진지가 하나도 없음 ----------------
def test_no_checkpoints():
    m, g = small_map(checkpoints=[])
    ch = choose_nearest(g, m.start, m.checkpoints)
    assert not ch.found
    assert "진지" in ch.message


# ---------------- 5. 갇혀서 어떤 진지에도 못 감 ----------------
def test_trapped_cannot_reach():
    walls = [
        Obstacle("w1", 20, 22, 30, 70),
        Obstacle("w2", 0, 22, 68, 70),
        Obstacle("w3", 0, 22, 30, 32),
    ]  # 출발점 (10,50)을 둘러싼 ㄷ자 + 맵 끝
    cp = Checkpoint("CP_OUT", 60, 50, radius=3)
    m, g = small_map(obstacles=walls, checkpoints=[cp])
    ch = choose_nearest(g, m.start, m.checkpoints)
    assert not ch.found
    ok, _ = judge(ch, oracle(g, m.start, m.checkpoints))
    assert not ok


# ---------------- 6. 판단 시간 0.2초 이내 ----------------
def test_decision_time(trap):
    m, g = trap
    t0 = time.perf_counter()
    ch = choose_nearest(g, SIGNAL_POS, m.checkpoints)
    elapsed_ms = (time.perf_counter() - t0) * 1000
    assert ch.found
    assert elapsed_ms < 200, f"판단이 너무 느려요: {elapsed_ms:.1f} ms"


# ---------------- 7. 위험 구역 가장자리에서 정확히 신호 ----------------
def test_danger_signal_at_zone_edge():
    wps = [(0.0, 50.0), (100.0, 50.0)]  # 오른쪽으로 곧게 가는 길
    zone = DangerZone("DZ", 60, 50, radius=10)  # x 50~70 구간이 위험
    _trail, t_sig, p_sig, z = drive_until_danger(wps, [zone], speed=10.0, dt=0.1)
    assert z is zone
    assert 50.0 <= p_sig[0] <= 51.0  # 가장자리(x=50) 바로 다음에서 신호
    assert t_sig == pytest.approx(5.0, abs=0.15)  # 50 ÷ 속도 10 = 5초
    # 위험 구역이 길에 없으면 신호 없음
    _, _, p_none, z_none = drive_until_danger(wps, [DangerZone("far", 50, 90, 5)], speed=10.0)
    assert p_none is None and z_none is None
