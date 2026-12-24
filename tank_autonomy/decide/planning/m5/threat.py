# ============================================================
# 셀48-3: tank_autonomy/decide/planning/m5/threat.py  (M5-4 고정 위험 구간: 맵만 보고 미리 계산)
#  - '위험 구간' = 적이 영역 안 어딘가에 서 있을 때 그 칸을 보고 + 사거리 안인 경우가 있는 칸
#      적 영역 안 THREAT_STEP m 간격 점마다 tank_autonomy/decide/planning/m5/risk 의 시선(_visible) + 사거리(_reach) -> 칸마다 '맞힐 수 있는 적 자리 비율'
#      포신 방향은 안 봄 (언제든 돌릴 수 있음) = 적이 어디 있든 위험할 수 있는 곳
#  - 쓰는 곳 (tank_autonomy/decide/planning/m5/cautious): 비율 > ENTER 인 칸 = 위험 구간. 들어가기 전 마지막 안전 칸에서 서서 관측
#      관측 칸 = 위험 구간 밖(어느 적 자리에서도 못 맞힘)인데 적 영역이 보이는 칸 (사거리보다 멀리서 보기)
#  - 맵 파일이 바뀌면 다시 계산 (data/m5_threat_<맵>.npz, 맵 파일 수정 시각으로 확인)
# ============================================================
import numpy as np

from tank_autonomy.decide.planning.common.terrain import ROOT
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.risk import RiskMap
from tank_autonomy.decide.planning.m5.sight import load_objects

THREAT_STEP = 6.0
ENTER = 0.0  # 이 비율을 넘으면 위험 구간 (0 = 한 자리에서라도 맞힐 수 있으면)


def compute(map_name=w.MAP_NAME, every=3):
    R = RiskMap(load_objects(map_name))
    P = [tuple(q) for q in R.cand if w.in_area(*q)][::every]
    hit = np.zeros((300, 300), np.int32)
    see = np.zeros((300, 300), np.int32)
    for q in P:
        v = R._visible(q)
        ok, _ = R._reach(q)
        hit += ok & v
        see += v
    hit_f, see_f = hit / len(P), see / len(P)
    hit_f[R.area] = see_f[R.area] = np.nan
    return hit_f, see_f, len(P)


def load(map_name=w.MAP_NAME):
    """(맞힐 수 있는 적 자리 비율, 보이는 적 자리 비율) [ix, iz]"""
    src = ROOT / "data" / "maps" / f"{map_name}.map"
    f = ROOT / "data" / f"m5_threat_{map_name}.npz"
    if f.exists():
        D = np.load(f)
        if float(D["mtime"]) == src.stat().st_mtime:
            return D["hit"], D["see"]
    hit, see, n = compute(map_name)
    np.savez_compressed(f, hit=hit, see=see, n=n, mtime=src.stat().st_mtime)
    return hit, see


def along(route_pts, grid):
    i = np.clip(route_pts[:, 0].astype(int), 0, 299)
    j = np.clip(route_pts[:, 1].astype(int), 0, 299)
    return np.nan_to_num(grid[i, j])
