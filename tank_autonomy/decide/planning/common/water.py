# ============================================================
# 셀40-2: tank_autonomy/decide/planning/common/water.py  (물 판별: 강·호수 자리)
#  - 왜 필요한가
#      시뮬레이터 API 는 물을 알려 주지 않고 장애물 목록에도 없음 -> 랜덤 배치가 우리·적을 물에 떨굴 수 있었음
#  - 방법: 시뮬레이터 near_map 화면 캡처에서 물 색(진한 청록)인 1 m 칸을 따서 저장한 mask
#      data/maps/terrain/near_map_water.npy (300x300, mask[z, x])
#      (DEM 높이로 추정해 봤더니 호수와 강 사이 풀밭까지 물로 잡혀서 화면 기준으로 함)
#  - 물가 MARGIN m 는 전차가 걸치므로 같이 물로 봄
#  - is_start_ok: 전차를 떨궈도 되는 땅 = 강 서쪽 본 땅에서 물, 회색 자갈 물가, 절벽, 맵 가장자리 10 m 를 뺀 것
#      data/maps/terrain/near_map_start.npy (같은 캡처에서 풀 색으로 땀, 사용자가 표시한 구역 기준)
# ============================================================
from functools import lru_cache

import numpy as np

from tank_autonomy.decide.planning.common.terrain import ROOT

MARGIN = 3
SIZE = 300


@lru_cache(maxsize=1)
def water_mask():
    """mask[z, x] = True 면 물 또는 물가"""
    out = np.load(ROOT / "data" / "maps" / "terrain" / "near_map_water.npy")
    for _ in range(MARGIN):
        g = out.copy()
        g[1:] |= out[:-1]
        g[:-1] |= out[1:]
        g[:, 1:] |= out[:, :-1]
        g[:, :-1] |= out[:, 1:]
        out = g
    return out


@lru_cache(maxsize=1)
def start_mask():
    return np.load(ROOT / "data" / "maps" / "terrain" / "near_map_start.npy")


def is_start_ok(x, z):
    i, j = int(round(x)), int(round(z))
    return 0 <= i < SIZE and 0 <= j < SIZE and bool(start_mask()[j, i])


def is_water(x, z):
    i, j = int(round(x)), int(round(z))
    return 0 <= i < SIZE and 0 <= j < SIZE and bool(water_mask()[j, i])
