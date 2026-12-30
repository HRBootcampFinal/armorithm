# ============================================================
# 셀50-1: experiments/planning/m6/nav.py  (M6: 맵을 다 아는 A* vs 장애물을 모른 채 라이다로 자율주행)
#  - 목적 (사용자, 2026-12-29): 같은 무작위 장애물 맵에서
#      (가) known: 맵 장애물을 처음부터 다 알고 A* 최단경로를 찍어 주행
#      (나) lidar: 장애물을 모른 채 출발. 인식팀 라이다 지도(realmap.Mapper)가 알려 주는 장애물만 보고 A* 를 다시 찍으며 주행
#    -> 두 주행이 얼마나 같은지 비교. M4·M5 와 별개 (M4 주행 추종기·M5 장애물 피하기만 가져다 씀)
#  - 공평하게: 두 방식 모두 같은 함수(make_route)로 경로를 만듦. 다른 것은 '장애물 목록'뿐
#      known = .map 물체 상자 (tank_autonomy/decide/planning/m5/prefabs 크기) / lidar = 라이다 지도의 장애물 칸 (1 m 칸 -> 같은 줄끼리 이어 붙인 상자)
#  - lidar 에서 모르는 칸(0)은 '빈 곳'으로 보고 경로를 짬 (가 봐야 아니까). 새 장애물이 남은 길을 막으면 그 자리에서 다시 찍음
#  - 경로 다듬기: M4 drive._round 는 장애물 상자 수 x 점 수 x 2500번이라 라이다 칸(수천 개)에 너무 느림
#      -> 장애물까지 거리 지도(0.5 m 칸, distance transform)로 같은 일을 함. 두 방식 모두 이것을 씀
# ============================================================
import json
import os
import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.config import EDGE_MARGIN, INFLATE, MAPS_DIR
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData, Obstacle
from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m5.prefabs import box

# 셀50-13: 맵 여러 개 시험 (사용자 2026-12-29: 맵 3개 x 10판, lidar + yolo).
#   맵별 출발·도착은 여기 MAPS 에 적어 둠. 실행할 때 --map 이름 (없으면 NewMap). 표에 없는 맵은 --start x,z --finish x,z 로 줌
XZ = tuple[float, float]  # (x, z) m

MAPS = {
    "NewMap": (
        (23.4, 23.8),
        (266.4, 286.4),
    ),  # 사용자 그림 (2026-12-29): 왼쪽 아래 원 -> 오른쪽 위 원
}


def _xz(v):
    a, b = (float(t) for t in v.split(","))
    return (a, b)


MAP_NAME = os.environ.get("M6_MAP", "NewMap")
START, FINISH = MAPS.get(MAP_NAME, (None, None))
if os.environ.get("M6_START"):
    START = _xz(os.environ["M6_START"])
if os.environ.get("M6_FINISH"):
    FINISH = _xz(os.environ["M6_FINISH"])
if START is None or FINISH is None:
    raise SystemExit(
        f"[M6] {MAP_NAME} 의 출발·도착을 모름 -> --start x,z --finish x,z 로 주거나 experiments/planning/m6/nav.py 의 MAPS 에 적어 주세요"
    )
FINISH_R = 8.0  # 도착 원 반지름 (m)
CLEAR = d.CLEAR  # 4.0 m: 다듬은 경로가 장애물에서 지키는 거리 (M4 와 같음)
FIELD = 0.5  # 거리 지도 칸 (m)
BLOCK_NEAR = CLEAR - 0.5  # lidar: 남은 길이 새 장애물 칸에 이보다 가까워지면 다시 찍음 (3.5 m)
#   가짜 판 1229_105052: 4.5 m 로 했더니 다듬은 경로(장애물에서 4 m 까지 붙음)가 다시 찍어도 또 걸려 28번 다시 찍고 16초 늦음
#   -> 경로 다듬기가 스스로는 절대 만들지 않는 거리(CLEAR 보다 가까움)일 때만 '막혔다'로 봄
LOOK_AHEAD = 90.0  #   남은 길 중 이만큼 앞까지만 봄 (m)
SKIP_NEAR = (
    6.0  #   바로 앞 이만큼은 안 봄: 장애물 옆에 서 있으면 새 길도 그 자리에서 시작하므로 늘 걸림
)


def finish_dict(f: XZ = FINISH, r: float = FINISH_R) -> dict:
    return {"x": f[0], "z": f[1], "w": 2 * r, "h": 2 * r}


def true_boxes(map_name: str = MAP_NAME) -> list[Obstacle]:
    m = json.loads((MAPS_DIR / f"{map_name}.map").read_text(encoding="utf-8"))
    if (
        m.get("terrainIndex", 5) != 5
    ):  # 셀50-13: 지형(DEM)은 terrainIndex 5 (forest_river) 하나만 있음
        print(
            f"[경고] {map_name}.map 의 terrainIndex {m.get('terrainIndex')} -> 우리 DEM(5번 지형)과 다름. 언덕 감속·화면 지형이 틀림"
        )
    return [box(o) for o in m["obstacles"]]


def cell_boxes(grid_zx: np.ndarray) -> list[Obstacle]:
    """라이다 지도 grid[iz][ix] (2 = 장애물) -> 상자 목록. 같은 줄(z)에서 붙어 있는 칸은 하나로 이음
    셀50-5: 칸 전체(1 m)로 둠 (실제보다 0 ~ 1 m 크게 = 안전한 쪽)
      셀50-3 에서 칸 가운데 점으로 줄였더니 바위 면이 실제보다 0.5 m 안쪽으로 잡혀 앞 모서리가 바위에 닿음 (가짜 판 1229_111127)
      그때 줄인 이유(원 4 m 검사가 계속 울림)는 셀50-4 의 차체 모양 검사로 없어짐"""
    g = np.asarray(grid_zx) == 2
    out = []
    for iz in np.nonzero(g.any(axis=1))[0]:
        row = np.r_[False, g[iz], False]
        edge = np.flatnonzero(row[1:] != row[:-1])
        for a, b in zip(edge[::2], edge[1::2]):
            out.append(Obstacle(f"c{iz}_{a}", float(a), float(b), float(iz), float(iz + 1)))
    return out


class Field:
    """장애물 상자까지 거리 (m), FIELD 칸 정밀도. 상자 안은 0"""

    def __init__(self, boxes, size=300.0):
        n = int(size / FIELD)
        occ = np.zeros((n, n), bool)  # [ix, iz]
        for o in boxes:
            i0, i1 = (
                int(max(0, math.floor(o.x_min / FIELD))),
                int(min(n, math.ceil(o.x_max / FIELD))),
            )
            k0, k1 = (
                int(max(0, math.floor(o.z_min / FIELD))),
                int(min(n, math.ceil(o.z_max / FIELD))),
            )
            occ[i0:i1, k0:k1] = True
        self.n = n
        self.d = distance_transform_edt(~occ) * FIELD if occ.any() else np.full((n, n), np.inf)

    def __call__(self, pts):
        p = np.asarray(pts, float).reshape(-1, 2)
        i = np.clip((p[:, 0] / FIELD).astype(int), 0, self.n - 1)
        k = np.clip((p[:, 1] / FIELD).astype(int), 0, self.n - 1)
        return self.d[i, k]


def _round(pts, field, passes=2500):
    """drive._round 와 같은 일 (꺾인 자리를 둥글게, 장애물에서 CLEAR 는 지킴). 거리 계산만 거리 지도로"""
    p = pts.copy()
    for k in range(passes):
        q = p.copy()
        q[1:-1] = p[1:-1] + 0.5 * ((p[:-2] + p[2:]) / 2 - p[1:-1])
        d0, d1 = field(p), field(q)
        ok = (d1 >= CLEAR) | (d1 >= d0)
        p[ok] = q[ok]
        if k % 100 == 99:
            p = _resample_keep(p, field)
    return _resample_keep(p, field)


def _resample_keep(p, field):
    """셀50-16: 1 m 간격으로 다시 놓되, 장애물에 CLEAR 보다 더 가까워지면 다시 놓지 않음.
    전에는 다시 놓을 때마다 모서리 쪽으로 0.2~0.5 m 씩 밀려 들어가 쌓임 (90° 모서리에서 4 m -> 0.5 m, 시험 test_m6_nav)"""
    q = d._resample(p)
    before, after = float(field(p).min()), float(field(q).min())
    return q if after >= min(CLEAR, before) - 0.05 else p


@dataclass
class Plan:
    route: d.Route
    raw: list  # A* 꺾인 점 (다듬기 전)
    ms: float  # 계산 시간
    freed: int = 0  # 출발점 둘레에서 풀어 준 칸 수


LEAD_SEC, LEAD_MAX, LEAD_MIN = (
    0.9,
    16.0,
    3.0,
)  # 셀50-15: 0.7 s / 10 m -> 0.9 s / 16 m (빠를수록 직진 구간을 길게: 20 m/s 면 한 틱 반)   # 셀50-11 다시 찍을 때 시작점: 속도 x 0.7초 앞, 3~10 m


def lead_point(
    pos: XZ,
    heading: float,
    v: float,
    field: "Field",
    sec: float = LEAD_SEC,
    max_m: float = LEAD_MAX,
    min_m: float = LEAD_MIN,
) -> XZ | None:
    """셀50-11: 달리는 중에 다시 찍을 때 새 경로를 시작할 자리 = 지금 방향으로 (속도 x sec) m 앞 (min_m~max_m).
    왜: 지금 자리에서 시작하면 새 길의 첫 꺾임이 커서 추종기가 서서 방향부터 맞춤 (실제 판 1229_125101 17.8초: 10 m/s -> 0, 약 4초 손해).
    그 사이 길이 장애물에 CLEAR-0.5 m 보다 가까우면 짧게 줄이고, min_m 보다 짧아지면 None (지금 자리에서 시작)"""
    L = min(max_m, v * sec)
    h = math.radians(heading)
    while L >= min_m:
        q = (pos[0] + L * math.sin(h), pos[1] + L * math.cos(h))
        if 5 < q[0] < 295 and 5 < q[1] < 295:
            n = max(2, int(L / 0.5))
            seg = [
                (pos[0] + (q[0] - pos[0]) * k / n, pos[1] + (q[1] - pos[1]) * k / n)
                for k in range(1, n + 1)
            ]
            if field is None or float(np.min(field(seg))) >= CLEAR - 0.5:
                return q
        L -= 2.0
    return None


def _round_joint(pts, field, n_head, half=12, passes=300):
    """lead 직선 끝 이음매 둘레(앞뒤 half 점)만 둥글게. 직선 앞부분(n_head - half 까지)은 그대로"""
    p = pts.copy()
    a, b = max(1, n_head - half), min(len(p) - 1, n_head + half)
    for _ in range(passes):
        q = p.copy()
        q[a:b] = p[a:b] + 0.5 * ((p[a - 1 : b - 1] + p[a + 1 : b + 1]) / 2 - p[a:b])
        ok = (field(q[a:b]) >= CLEAR) | (field(q[a:b]) >= field(p[a:b]))
        p[a:b][ok] = q[a:b][ok]
    return d._resample(p)


def make_route(
    start: XZ,
    finish: XZ,
    boxes: list[Obstacle],
    field: "Field | None" = None,
    lead: XZ | None = None,
) -> "Plan | None":
    """장애물 상자 -> A* (5 m 부풀림, 가장자리 3 m) -> 꺾인 점 -> 둥글게 -> 속도 계획. 못 찾으면 None
    lead: 셀50-11 새 길을 이 점에서 A* 로 시작하고, 앞에 지금 자리 -> lead 직선을 붙임 (lead_point 참고)"""
    import time

    t0 = time.perf_counter()
    begin = lead or start
    grid = build_grid(MapData("m6", 300, begin, finish, boxes), inflate=INFLATE, edge=EDGE_MARGIN)
    freed = 0
    for p, r in (
        (begin, 4.0),
        (finish, 3.0),
    ):  # 장애물 바로 옆에서 다시 찍을 때: 서 있는 자리는 지나갈 수 있다고 봄
        c = grid.to_cell(p)
        k = int(math.ceil(r))
        sub = grid.blocked[max(0, c[0] - k) : c[0] + k + 1, max(0, c[1] - k) : c[1] + k + 1]
        freed += int(sub.sum())
        sub[:] = False
    res = astar(grid, begin, finish)
    if not res.found:
        return None
    raw = smooth_path(grid, res.cells, begin, finish)
    field = field or Field(boxes)
    if lead is not None:
        # 셀50-15: 지금 자리 -> lead 직선은 둥글게 펴지 말고 그대로 (차체 방향 그대로 직진). 이음매만 조금 펴기
        #   전에는 전체를 둥글게 펴서 새 길 시작 방향이 차체와 5~17° 어긋남 -> 20 m/s 에서 바로 꺾다가 좌우로 흔들림 (실제 판 1230_165235)
        tail = _round(d._resample([tuple(q) for q in raw]), field)
        head = d._resample([tuple(start), tuple(lead)])
        n_head = len(head)
        pts = np.vstack([head[:-1], tail])
        pts = _round_joint(pts, field, n_head)
        raw = [tuple(start)] + [tuple(q) for q in raw]
    else:
        pts = _round(d._resample(raw), field)
    s, v = d._speeds(pts)
    return Plan(d.Route(pts, s, v), raw, (time.perf_counter() - t0) * 1000, freed)


def blocked_ahead(
    route: d.Route, i: int, field: "Field", near: float = BLOCK_NEAR, look: float = LOOK_AHEAD
) -> tuple[float, XZ] | None:
    """남은 길(i 번째 점부터 look m)이 장애물에 near 보다 가까운 첫 자리 -> (남은 거리 m, 점) 또는 None"""
    s, i0 = route.s, i
    i = min(len(s) - 1, int(np.searchsorted(s, s[i0] + SKIP_NEAR)))
    j = min(len(s) - 1, int(np.searchsorted(s, s[i] + look)))
    seg = route.pts[i : j + 1]
    if not len(seg):
        return None
    dist = field(seg)
    bad = np.flatnonzero(dist < near)
    if not len(bad):
        return None
    k = int(bad[0])
    return float(s[i + k] - s[i0]), (float(seg[k][0]), float(seg[k][1]))


EYE = 1.06  # 라이다 높이 (지면 위, 인식팀 check.py 와 같음)
SEE_H = 2.0  # 땅 위 이 높이가 보이면 장애물을 잡는다고 봄 (셀50-6)
#   처음엔 0.5 m (인식팀 장애물 최저 높이) -> 구릉이 많아 보이는 거리가 자주 15 m 로 줄어 lidar 판이 2배 느림 (가짜 판 1229_111608)
#   이 맵 장애물은 모두 3 m 이상 (집 10, 바위·나무 3) -> 윗부분(2 m)만 보여도 잡힘. 낮은 장애물(1~2 m)이 있는 맵이면 다시 낮춰야 함
SEE_MAX = 60.0  # 인식팀 지도는 60 m 까지만 씀
DETECT_SEC = (
    1.6  # 처음 보인 뒤 우리가 알기까지: 두 번 관측(0.55 x 2) + 지도 반영 약 0.3 + 명령 지연
)
STOP_MARGIN = 6.0  # 장애물 앞에서 이만큼은 남기고 서야 함 (앞코 3.5 + 여유)
V_SAFE_MIN = 6.0


def visible_ahead(
    route: d.Route, i: int, terrain, look: float = SEE_MAX, step: float = 2.0
) -> float:
    """셀50-3: 남은 길을 따라 어디까지 땅(+SEE_H)이 보이나 (m). 언덕 꼭대기 너머는 안 보임 -> 거기 장애물은 늦게 나타남
    가짜 판 1229_105253: (134,147) 언덕 너머 바위가 20 m 앞에서야 잡혀 19 m/s 로 부딪힘"""
    s, pts = route.s, route.pts
    j = min(len(s) - 1, int(np.searchsorted(s, s[i] + look)))
    if j <= i:
        return look
    o = pts[i]
    oy = float(terrain.height(*o)) + EYE
    for k in range(i + 1, j + 1, max(1, int(step))):
        p = pts[k]
        dist = math.dist(o, p)
        n = max(2, int(dist))
        xs, zs = np.linspace(o[0], p[0], n + 1)[1:-1], np.linspace(o[1], p[1], n + 1)[1:-1]
        ty = float(terrain.height(*p)) + SEE_H
        ray = oy + (ty - oy) * np.arange(1, n) / n
        if len(xs) and (terrain.heights(xs, zs) > ray).any():
            return float(s[k] - s[i])
    return float(s[j] - s[i]) if s[j] - s[i] < look - 1 else look


FREE_HW = 1  # 셀50-14: 확인된 빈 길 = 경로 점 둘레 (2 x FREE_HW + 1) m 칸이 모두 '빈 곳'(1)
FREE_SKIP = 4.0  #   바로 앞 이만큼은 안 봄 (차체 밑 칸)


def free_ahead(
    route: d.Route,
    i: int,
    grid: np.ndarray,
    look: float = SEE_MAX,
    hw: int = FREE_HW,
    skip: float = FREE_SKIP,
) -> float:
    """셀50-14 (사용자 2026-12-30: 장애물 없는 구간은 빨리, '본 칸만 비어 있다'고 봄).
    남은 길을 따라 라이다로 '빈 곳'(grid 1) 이라고 확인된 칸이 몇 m 이어지나. 미확인(0)·장애물(2) 칸을 만나면 거기까지.
    실제 판 기록으로 다시 계산 (32채널 3판): 중앙값 31~34 m, 10% 21~23 m -> 낼 수 있는 속도 중앙값 15~17 m/s (고정 25 m 일 때 11.2)"""
    g = np.asarray(grid)
    s, pts = route.s, route.pts
    o = s[i]
    for k in range(i, len(s)):
        d = s[k] - o
        if d > look:
            free_ahead.why, free_ahead.at = "", None
            return look
        if d < skip:
            continue
        x, z = int(pts[k][0]), int(pts[k][1])
        blk = g[max(z - hw, 0) : z + hw + 1, max(x - hw, 0) : x + hw + 1]
        if blk.size == 0 or (blk != 1).any():
            free_ahead.why = "장애물" if (blk == 2).any() else "미확인 칸"
            free_ahead.at = (x, z)
            return float(d)
    free_ahead.why, free_ahead.at = "", None
    return look  # 도착까지 다 확인됨


def safe_speed(vis: float) -> float:
    """보이는 거리 안에서 알아채고(DETECT_SEC) 설 수 있는 속도. 브레이크는 거의 한 틱에 섬(30 m/s²)"""
    return max(V_SAFE_MIN, (vis - STOP_MARGIN) / (DETECT_SEC + 0.1))


def deviation(track: np.ndarray, ref: np.ndarray) -> tuple[float, float, float]:
    """track 의 각 점에서 ref 선(꺾은선)까지 가장 가까운 거리 -> (평균, 95%, 최대) m"""
    a = np.asarray(track, float)
    b = d._resample(np.asarray(ref, float), 0.5)
    out = np.empty(len(a))
    for k in range(0, len(a), 500):
        blk = a[k : k + 500]
        out[k : k + 500] = np.sqrt(((blk[:, None, :] - b[None, :, :]) ** 2).sum(-1)).min(axis=1)
    return float(out.mean()), float(np.percentile(out, 95)), float(out.max())


def track_length(track: np.ndarray) -> float:
    return path_length([tuple(p) for p in track]) if len(track) > 1 else 0.0


# ---------------- 셀50-4: M6 추종기 ----------------
HALF_LEN, HALF_WID = 3.5, 1.8  # 차체 (tank_autonomy/decide/planning/common/terrain 과 같음)


def _edge_points(boxes, step=0.5):
    """상자 테두리를 step 간격 점으로 (라이다 칸은 가운데 점/선이라 그대로)"""
    out = []
    for o in boxes:
        xs = np.linspace(o.x_min, o.x_max, max(2, int(math.ceil((o.x_max - o.x_min) / step)) + 1))
        zs = np.linspace(o.z_min, o.z_max, max(2, int(math.ceil((o.z_max - o.z_min) / step)) + 1))
        out += (
            [(x, o.z_min) for x in xs]
            + [(x, o.z_max) for x in xs]
            + [(o.x_min, z) for z in zs]
            + [(o.x_max, z) for z in zs]
        )
    return np.array(out) if out else np.zeros((0, 2))


class Guard:
    """'이대로면 박는다' 검사: 그 자리에서 차체 직사각형(+여유)에 장애물 점이 들어오면 True. 단, 지금 자리보다 더 깊어질 때만
    왜 (가짜 판 1229_110043, 1229_110457): M5 추종기는 전차를 반지름 4 m 원으로 보고 '4 m 안이면' 섬
      -> 라이다는 작은 나무(1 m)를 늦게 잡아서, 나무를 옆 3 m 로 스쳐 가는 길(차체 옆은 1.8 m 라 안 닿음)에서도 2 m/s 넘을 때마다 섬
      -> 실제 차체 모양으로 봄. 방향은 추종기가 미리 가 보는 점들 사이 방향 (첫 점은 지금 차체 방향)
    두 방식(known, lidar) 모두 이것을 씀"""

    def __init__(self, boxes, margin_len, margin_wid):
        self.pts = _edge_points(boxes)
        self.hl, self.hw = HALF_LEN + margin_len, HALF_WID + margin_wid
        self.r = math.hypot(self.hl, self.hw)
        self.buckets = {}
        for k, (x, z) in enumerate(self.pts):
            self.buckets.setdefault((int(x // 10), int(z // 10)), []).append(k)
        self.ref, self.prev, self.h = math.inf, None, 0.0

    def depth(self, p, h):
        """차체 직사각형 안으로 들어온 깊이 (m, 0 이면 안 닿음)"""
        ix, iz = int(p[0] // 10), int(p[1] // 10)
        idx = [
            k
            for i in (ix - 1, ix, ix + 1)
            for j in (iz - 1, iz, iz + 1)
            for k in self.buckets.get((i, j), ())
        ]
        if not idx:
            return 0.0
        q = self.pts[idx] - p
        a = math.radians(h)
        along = q[:, 0] * math.sin(a) + q[:, 1] * math.cos(a)
        side = q[:, 0] * math.cos(a) - q[:, 1] * math.sin(a)
        inside = np.minimum(self.hl - np.abs(along), self.hw - np.abs(side))
        return float(max(0.0, inside.max()))

    def clear(self, p):
        """가장 가까운 장애물 점까지 (m, 30 m 넘으면 inf)"""
        ix, iz = int(p[0] // 10), int(p[1] // 10)
        idx = [
            k
            for i in range(ix - 3, ix + 4)
            for j in range(iz - 3, iz + 4)
            for k in self.buckets.get((i, j), ())
        ]
        return float(np.hypot(*(self.pts[idx] - p).T).min()) if idx else math.inf

    def reset(self, pos, heading):
        self.prev, self.h, self.h0 = pos, heading, heading
        self.ref = self.depth(pos, heading)

    def __call__(self, p):
        jump = math.dist(self.prev, p) if self.prev is not None else 0.0
        if jump > 6.0:  # 다른 핸들로 처음부터 다시 가 보는 중 (_dodge): 방향은 지금 차체 방향부터
            self.h = self.h0
        elif jump > 0.3:
            self.h = d.bearing(self.prev, p)
        self.prev = p
        dep = self.depth(p, self.h)
        return dep > 0 and dep > self.ref + 0.2


def _follower_cls():
    from tank_autonomy.decide.planning.m5.follow import FollowerM5

    class FollowerM6(FollowerM5):
        def __init__(self, route, boxes, **kw):
            super().__init__(route, boxes, **kw)
            self.set_boxes(boxes)

        def set_boxes(self, boxes):
            self.boxes = boxes
            self.hits, self.wide = Guard(boxes, 0.4, 0.4), Guard(boxes, 1.8, 1.0)

        def _dodge(self, p, h, v, steer):
            """셀50-15: '이대로면 박는다' 회피 검사가 핸들을 바꾼 횟수 기록 (좌우 흔들림 원인 확인용)"""
            w = super()._dodge(p, h, v, steer)
            DODGES["n"] += 1
            DODGES["list"].append(
                dict(
                    pos=[round(p[0], 1), round(p[1], 1)], v=round(v, 1), steer=round(steer, 2), to=w
                )
            )
            return w

        def step(self, pos, heading, speed):
            self.hits.reset(pos, heading)
            self.wide.reset(pos, heading)
            return super().step(pos, heading, speed)

    return FollowerM6


DODGES = {"n": 0, "list": []}
FollowerM6 = _follower_cls()


def escape(
    pos: XZ, heading: float, boxes: list[Obstacle], sec: float = 1.5, v: float = 3.0
) -> tuple:
    """셀50-6: 끼였을 때 빠질 명령. 뒤로 곧장/왼쪽/오른쪽, 앞으로 왼쪽/오른쪽을 차체 모양(+0.3 m)으로 미리 굴려 봄
    -> 도중에 지금보다 더 파고들지 않는 것 중, 끝에서 가장 덜 겹치고(같으면) 장애물과 가장 먼 것
    왜: 곧장 뒤로만 빼면 앞 모서리가 바위 모서리에 걸린 채 오히려 바위 안으로 들어감 (가짜 판 1229_112030: 같은 자리에서 끼임 풀기 3번 실패)"""
    g = Guard(boxes, 0.3, 0.3)
    start = g.depth(pos, heading)
    best, out = None, ("S", 0.5, "", 0.0)
    for ws, ad in (("S", ""), ("S", "A"), ("S", "D"), ("W", "A"), ("W", "D")):
        x, z, h = pos[0], pos[1], heading
        sgn = -1 if ws == "S" else 1
        turn = {"A": -1, "D": 1}.get(ad, 0) * d.YAW_FULL * 0.6
        worst = 0.0
        for _ in range(int(sec / 0.1)):
            h += turn * 0.1
            x += sgn * v * 0.1 * math.sin(math.radians(h))
            z += sgn * v * 0.1 * math.cos(math.radians(h))
            worst = max(worst, g.depth((x, z), h))
        if worst > start + 0.05:
            continue
        score = (-round(g.depth((x, z), h), 2), min(g.clear((x, z)), 30.0))
        if best is None or score > best:
            best, out = score, (ws, 0.5, ad, 0.6 if ad else 0.0)
    return out
