"""셀43-3: M4 맵 준비 검사. 장애물이 빠짐없이 들어가는지, 벽·집이 가리는지, 길과 진지가 살아 있는지"""

# ruff: noqa: E402
from tests.planning.need import need_m4

need_m4()  # 맵 데이터나 추가 패키지가 없으면 이 파일은 건너뜀

import json
from collections import Counter

import pytest

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.m3 import duel
from tank_autonomy.decide.planning.m4 import obstacles as ob

EVERY, COVER, _ = ob.load_boxes()
CPS = json.loads((ob.MAPS / "m4_near_map_checkpoints.json").read_text(encoding="utf-8"))


def test_all_obstacles_loaded():
    assert Counter(ob.kind_of(o.name) for o in EVERY) == {
        "Tree003": 24,
        "Tree001": 2,
        "Rock002": 35,
        "House001": 9,
        "Wall002x5": 5,
        "Rock001": 4,
    }


def test_low_rock_is_not_cover():
    assert len(COVER) == 75
    assert not any(ob.kind_of(o.name) == "Rock001" for o in COVER)


def test_unknown_prefab_raises(tmp_path, monkeypatch):
    (tmp_path / "x.map").write_text(
        json.dumps({"obstacles": [{"prefabName": "Tower_1"}]}), encoding="utf-8"
    )
    monkeypatch.setattr(ob, "MAPS", tmp_path)
    with pytest.raises(ValueError, match="Tower"):
        ob.load_objects("x")


@pytest.mark.parametrize("kind", ["Wall002x5", "House001"])
def test_new_cover_blocks_sight(kind):
    """벽·집 하나만 두고: 있을 때 안 보이는 칸이, 없을 때는 보임"""
    o = next(b for b in COVER if ob.kind_of(b.name) == kind)
    cx, cz = (o.x_min + o.x_max) / 2, (o.z_min + o.z_max) / 2
    across_x = (o.x_max - o.x_min) < (o.z_max - o.z_min)

    def step(d):
        return (cx + d, cz) if across_x else (cx, cz + d)

    enemy, behind = step(-12), step(9)

    class Flat:  # 지형 효과는 빼고 상자만 봄
        def height(self, x, z):
            return 0.0

        def heights(self, xs, zs):
            import numpy as np

            return np.zeros(np.shape(xs))

    assert duel.VisField(enemy, [], terrain=Flat()).visible(behind)
    assert not duel.VisField(enemy, [o], terrain=Flat()).visible(behind)


def test_route_start_to_finish():
    s, f = (CPS["start"]["x"], CPS["start"]["z"]), (CPS["finish"]["x"], CPS["finish"]["z"])
    grid = build_grid(MapData("m4", 300, s, f, EVERY))
    assert astar(grid, s, f).found  # PathResult 는 못 찾아도 참이라 .found 로 봄


@pytest.mark.parametrize("cp", CPS["checkpoints"], ids=lambda c: f"cp{c['id']}")
def test_checkpoint_has_room_to_park(cp):
    """진지 타원 안에, 장애물에서 2 m 이상 떨어져 설 수 있는 자리가 있음"""

    def free(x, z):
        return not any(
            o.x_min - 2 < x < o.x_max + 2 and o.z_min - 2 < z < o.z_max + 2 for o in EVERY
        )

    spots = [
        (x + 0.5, z + 0.5)
        for x in range(300)
        for z in range(300)
        if ((x + 0.5 - cp["x"]) / (cp["w"] / 2)) ** 2 + ((z + 0.5 - cp["z"]) / (cp["h"] / 2)) ** 2
        <= 1
        and free(x + 0.5, z + 0.5)
    ]
    assert spots
