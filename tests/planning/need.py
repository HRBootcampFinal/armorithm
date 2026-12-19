"""M4 시험에 필요한 맵 데이터·패키지가 없으면 실패 대신 건너뛰게 한다 (공개 저장소라 맵 데이터는 올리지 않음)"""

import pytest

from tank_autonomy.decide.planning.common.config import MAPS_DIR

M4_FILES = (
    "m4_near_map.map",
    "m4_near_map_boxes.json",
    "m4_near_map_checkpoints.json",
    "m4_random.json",
    "m4_scenarios.json",
    "near_map.map",
    "near_map_checkpoints.json",
    "terrain/forest_river_dem.asc",
    "terrain/near_map_start.npy",
    "terrain/near_map_water.npy",
)


def need_m4() -> None:
    for pkg in ("scipy", "flask", "matplotlib"):
        pytest.importorskip(pkg)
    missing = [f for f in M4_FILES if not (MAPS_DIR / f).exists()]
    if missing:
        pytest.skip(f"data/maps 에 파일 없음: {', '.join(missing)}", allow_module_level=True)
