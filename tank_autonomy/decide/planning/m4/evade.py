# ============================================================
# 셀44-3: tank_autonomy/decide/planning/m4/evade.py  (M4-5: 적을 발견하면 달리면서 진지를 고르고 그쪽 경로를 만듦)
#  - 입력: 우리 상태(위치·방향·속도·지금 먹고 있는 명령) + 인식 결과(perception.Observation: 적 위치, 포신 방향·각도)
#  - 방법 (M2·M3에서 배운 대로 '계산과 제어가 같은 규칙')
#      1) 후보: 진지 4개 x 들어가는 쪽 2개 (원의 긴 축 방향으로 들어가야 한 틱 10 m 속도로도 원 안에 섬) + 곧장 가기
#      2) 후보마다 실제 주행 제어(drive.Follower)와 전차 모델(drive.Physics)로 끝까지 미리 달려 봄 -> 도착 시각, 서는 자리
#      3) 같은 궤적에서 '적 포신이 우리를 쫓아와 겨누는 시각'과 '적에게 보이는 구간'을 계산 (적 포탑 속도는 M3 실측)
#         적이 쏠 수 있다 = 겨눠짐 + 보임 -> 그전에 가려지면(+도착한 자리도 가려지면) 안전
#      4) 고르기: 안전 + 여유 MARGIN 이상 > 안전 > 안 맞는 쪽 순, 같은 등급이면 도착이 빠른 것
#  - 적과 같은 쪽 진지(적에게 보이는 진지)는 따로 규칙을 두지 않아도 4)에서 걸러짐: 서는 자리가 보이면 안전이 아님
#  - 왜 Dijkstra 장(field) 인가: A* 는 한 번에 50~200 ms 라 후보 10개면 1초 이상. 목표마다 한 번 계산해 두고
#      (scipy) 어느 자리에서든 predecessor 를 따라가면 길이 나옴
#  - 왜 장애물 여유 3 m 인가: 기존 5 m 는 진지 1·4 번 원 안이 막힌 칸이라 들어가는 길이 없었음 (셀44 측정)
#  - 셀44-8 에서 바뀐 점 (가짜 시뮬레이터 12개 중 A4 A6 B2 B5 B6 실패 -> 원인별로)
#      a) 경로 첫머리 = 지금 속도로 실제로 돌 수 있는 원호 (왼쪽·오른쪽 각각 후보). 전에는 꺾인 선이라 19 m/s 에서 크게 벗어남 (B5 B6)
#      b) 적이 '겨눴다'를 예/아니오 대신 쏠 확률(risk)로: 포신이 지금 우리 방향 ~ 한 틱 앞 방향 사이에 있으면 그 사이가 좁을수록 위험.
#         전에는 옆으로 빨리 달리면 앞서 겨눈 만큼 늘 어긋나서 '영영 못 겨눔'으로 계산했는데 실제로는 쏨 (A6)
#      c) 다시 판단(replan): 적이 멈춘 게 확인되면 위치 후보가 하나로 줄어듦 -> 지금 경로의 등급이 나빠졌고 더 나은 등급이 있으면 갈아탐 (A4 B2)
#      f) 준비(prepare)와 판정(decide)을 나눔: 후보 길 + 미리 달려 보기는 적과 상관없음 -> 발견 전에 매 틱 해 둠
#         발견한 틱에는 적 조준 계산만 -> 그 틱의 명령부터 바로 꺾음. 전에는 판단 0.5초 사이에 가까운 진지로 꺾을 자리를 지나침
#         (준비에는 적 정보가 안 들어감 = '발견 전에는 적 위치를 모른다'를 지킴)
#      d) 다시 판단할 때는 뒤에서 계산, 그동안에도 달리므로 '한 틱 뒤의 우리'에서 출발하는 경로를 만듦 (ahead)
#      e) 불리 판정: 적 포신(좌우·위아래)으로 '원래 길을 그대로 가면 쏠 확률'을 계산 -> RISK_OK 안이면 불리하지 않음 = 안 피하고 계속 감
#         전에는 발견하면 무조건 피해서, 그냥 가면 안 맞을 판에서 피하다 맞기도 함. 적이 보이는 동안 계속 다시 판정
#      g) 셀44-10: 흔들어도 되는 길만 인정. 집 모서리에 붙는 길은 방향 몇 도 차이로 '7초 도착'이 '중간에 정지, 29초'로 바뀜 (A2 의 3번 진지)
#         -> 방향·속도·지연을 조금 바꿔(SHAKE) 첫 SHAKE_SEC 초를 다시 달려 보고, 하나라도 서거나 부딪히면 guard_stops 로 셈
#         서 있을 때(장애물 앞에서 멈춤)는 제자리에서 돌 수 있으므로 방향과 상관없이 길을 새로 만듦
#      h) 셀44-15: e) 를 없앰. 불리 판정은 포신으로 (aim.judge: 적이 먼저 겨누면 불리), 불리하면 무조건 진지로
#      i) 셀44-18: 진지가 적에게서 FAR m 보다 가까우면 뒤로 미룸 (실제 B1: 적과 36 m 인 3번 진지에 숨음 -> 사용자: 안 보여도 너무 가까워 위험)
#         갈 만한 길이 없을 때도 '서면 보이는 진지'는 맨 나중 (실제 B5: 보이는 1번 진지로 가다가 멈춰서 맞음)
#         꺾는 길 후보에 조금 더 가서 꺾는 길(WAITS)을 더함: 발견 자리가 3 m 달라졌다고 갈 길이 없어지지 않게
#      j) 셀44-19: 길을 장애물에서 WIDE m 띄움 (안 되면 INFLATE). 실제 B1 4번 진지: 바위 2.4 m 옆에서 꺾다가 차체 모서리와 포신이 17번 부딪힘,
#         실제 B5: 2번 진지로 가는 짧은 길이 바위에 붙어 있어 '걸릴 위험' 으로 밀리고, 적 22 m 앞을 크게 도는 길이 뽑힘
#         전차를 점이 아니라 차체 네모(hull_gap)로 검사. 고르는 값 = 도착 + 노출 시간 + 적에게 다가간 만큼 (cost_s)
#  - 적 모델: 발견 틱에 멈추고 즉시 조준(REACT 0), 명령은 한 틱 뒤에 먹음, 우리를 한 틱 앞서 겨눔 (적 서버와 같은 규칙)
# ============================================================
import itertools
import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from tank_autonomy.act.maneuver.rear_exposure import rear_exposed_track_mask
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.common.terrain import (
    BODY_H,
    EYE_H,
    HALF_LEN,
    HALF_WID,
    PITCH_MAX,
    PITCH_MIN,
    get_terrain,
)
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import sight as si

INFLATE = 3.0
WIDE = 5.0  # 되도록 장애물에서 이만큼 띄운 길 (m): 차체 모서리 3.9 + 따라가는 오차 1
LONGER = 15.0  # 띄운 길이 이보다 더 돌아가면 INFLATE 길을 씀 (m)
REAR_HALF_DEG = 41.0  # 후면 범위(정후방 ± 이 각, 실측 경계 137.7~139.9°, SRS-1-MAN-002)
REAR_W = 0.0  # 후면 노출 1초의 벌점(초). 0 = 기록만 하고 고르기에는 안 씀
EXPOSE_W, NEAR_W = 1.0, 0.1  # 노출 1초 = 1초 늦는 것, 적에게 10 m 다가감 = 1초 늦는 것
ENTRY_PAST = 10.0  # 들어가는 점 = 원 긴 반지름 + 이만큼 앞
ANCHOR = (
    4.0,
    12.0,
)  # 지금 방향으로 이만큼 곧장 가다가 꺾음 (달리던 차가 갑자기 옆으로 못 꺾으니까): 0.5 x 속도, 이 범위로 제한
CHAIKIN = (3, 2, 1, 0)  # 모서리 둥글리기 횟수 (장애물 여유가 모자라면 줄여 가며 시도)
HULL = 1.9  # 중심 ~ 장애물: 이보다 가까우면 차체가 닿음 (반폭 1.5 ~ 1.8). 셀44-17: 전에는 1.2 라 바위에 붙는 길도 골랐음
HULL_GAP = 0.2  # 차체 네모와 장애물 사이 (m)
MIN_CLEAR = 2.0
RISKY_S = 8.0  # 셀44-21: 미리 달려 보면 닿긴 하지만 바위에 스칠 수 있는 길의 벌점 (초). 걸리면 길을 다시 찾는 데 드는 시간쯤
ROOMY, TIGHT_S = 2.5, 2.0  # 여유가 ROOMY m 보다 좁은 길은 이만큼(초) 늦게 닿는 것으로 침
FAR = 60.0  # 진지와 적 사이가 이보다 가까우면 위험 (m). 실제로 맞을 뻔한 포탄은 38 ~ 42 m 에서 쏜 것, 59 m 부터는 앞에 떨어짐
WAITS = (
    6.0,
    12.0,
    18.0,
)  # 바로 꺾는 길이 하나도 안 되는 진지만: 이만큼 더 곧장 가다 꺾는 후보 (m). 실제 로그 8판 x 18 자리: 갈 곳 없음 14 -> 0
HORIZON = 30.0
SAMPLE = 0.2  # 노출·조준 계산 간격 (초)
SHAKE = ((4.0, 1.5, 0.0), (-4.0, -1.5, 0.2))  # (방향 °, 속도 m/s, 지연 초)
SHAKE_SEC = 7.0
RISK_OK = 0.10  # 쏠 확률이 이 안이면 안전으로 봄
ARC_RATE = 33.0  # 경로 첫 원호의 °/s (핸들 최대 40 보다 작게: 나머지는 바로잡는 몫)
ARC_STEP = 10.0
ARC_MAX = 270.0
MARGIN = 0.4  # 적 조준보다 이만큼 먼저 가려져야 '여유 있음'
E_REACT = 0.0  # M4: 적은 보이자마자 즉시 조준
E_DELAY = d.TICK  # 명령이 먹기까지
E_LEAD = 0.55  # 적이 우리를 이만큼 앞서 겨눔 (적 서버 LEAD_SEC)
E_YAW, E_UP, E_DOWN = 40.0, 6.0, 3.5
YAW_TOL, PITCH_TOL = 1.0, 1.5
PITCH_SLACK = (
    0.5  # 경사 한계는 적이 선 자리 1 m 차이로도 바뀜 -> 한계에 이만큼 못 미쳐도 쏠 수 있다고 봄
)
LAG = d.LAG_REAL  # 미리 달려 볼 때 명령이 먹는 지연 (실측)
# 셀44-4: 적 위치 불확실. 발견 순간 적은 아직 달리고 있고, 멈추라는 신호가 가서 서기까지 앞으로 5~10 m 더 감
#   (첫 B2 실험: 발견 (46.5, 160.6) -> 실제 조준·발사 자리 (47.4, 150.9). 그 자리는 위아래 한계가 달라서
#    모델은 '못 쏨', 실제는 쏨 -> 우리가 고른 진지 근처에서 맞음)
#   -> 적이 포신 방향(= 달리던 방향)으로 0 / 5 / 10 m 더 간 세 경우를 모두 계산해서 하나라도 쏘면 쏜다고 봄, 가려짐도 전부 가려져야 가려짐
ENEMY_DRIFT = (0.0, 5.0, 10.0)


STEPS = np.arange(2000.0)


@dataclass
class Result:
    cp: int  # 진지 번호 (0 = 계획 경로 그대로, 피하지 않음)
    entry: int  # 들어가는 쪽 (+1 / -1 / 0)
    arrived: bool = False
    t_arrive: float = math.inf
    stop: tuple = None
    t_fire: float = None  # 적이 쏠 수 있게 되는 시각 (None = 안 쏨)
    t_aimed: float = None  # 보이든 말든 적 포신이 겨누는 시각
    t_hidden: float = None  # 이후 계속 안 보이는 시각
    end_hidden: bool = False
    min_clear: float = math.inf
    guard_stops: int = 0
    stops_mid: int = 0
    shaky: int = 0  # 조금 흔들어 달려 본 것 중 서거나 닿은 수
    length: float = 0.0
    margin: float = None
    note: str = ""
    n_safe: int = 0  # 적 위치 후보(ENEMY_DRIFT) 중 안전한 것의 수
    n_var: int = 1
    exposed_s: float = 0.0  # 가는 동안 적에게 보이는 시간 (초, 적 위치 후보 중 최대)
    rear_exposed_s: float = 0.0  # 그중 차체 후면이 적을 향한 시간 (초, 적 위치 후보 중 최대)
    near: float = math.inf  # 서는 자리 ~ 적 (m, 적 위치 후보 중 최소)
    hull_gap: float = math.inf  # 가는 동안 차체 네모 ~ 장애물 최소 (m, 0 = 닿음)
    closer: float = 0.0  # 가는 동안 발견 때보다 적에게 다가간 거리 (m, FAR 안에서만)
    pass_near: float = math.inf  # 가는 동안 적과 가장 가까운 거리 (m)
    risk: float = 0.0  # 적이 쏠 확률 (적 위치 후보 평균, 도착한 자리가 보이면 1)

    @property
    def drives_ok(self):
        return (
            self.arrived
            and self.guard_stops == 0
            and self.stops_mid == 0
            and self.min_clear >= HULL
            and self.hull_gap > HULL_GAP
            and self.shaky == 0
        )

    @property
    def risky(self):
        """안 서고 닿지만 스칠 수 있는 길. 셀44-21: 전에는 무조건 뒤로 밀어서, 노출이 16초인 길이 대신 뽑히기도 했음 -> 벌점으로"""
        return (
            not self.drives_ok
            and self.arrived
            and self.guard_stops == 0
            and self.stops_mid == 0
            and self.min_clear >= HULL
        )

    @property
    def safe(self):
        """적 위치 후보 전부에서 안 쏘고, 서는 자리도 가려짐"""
        return self.drives_ok and self.n_safe == self.n_var

    @property
    def tier(self):
        """0 여유 있게 안전 / 1 안전 / 2 일부 후보에서만 안전 (운에 맡김) / 3 어디서도 안전하지 않음"""
        if self.safe and self.margin is not None and self.margin >= MARGIN:
            return 0
        if self.safe:
            return 1
        return 2 if self.drives_ok and self.n_safe > 0 else 3

    @property
    def rank(self):
        """피신할 곳으로서: 0 숨고 적과 멂 / 1 숨지만 가까움 / 2 가려지지만 길이 빠듯함 / 3 서면 보임 / 4 못 감"""
        if self.arrived and self.end_hidden:
            return 2 if not (self.drives_ok or self.risky) else 0 if self.near >= FAR else 1
        return 3 if self.drives_ok else 4

    @property
    def cost_s(self):
        """도착 시간 + 좁은 길이면 TIGHT_S (셀44-17) + 노출 시간 + 적에게 다가간 만큼 (셀44-19)"""
        return (
            self.t_arrive
            + (TIGHT_S if self.min_clear < ROOMY else 0.0)
            + (RISKY_S if self.risky else 0.0)
            + EXPOSE_W * self.exposed_s
            + REAR_W * self.rear_exposed_s
            + NEAR_W * self.closer
        )

    def key(self):
        # 피신할 수 있는 곳 중에서 안전한 곳, 없으면 가장 빨리 닿는 곳 (셀44-13 사용자 규칙, 셀44-18 거리)
        return (self.rank, min(self.tier, 2), self.cost_s, self.risk)

    def brief(self):
        return {
            "cp": self.cp,
            "entry": self.entry,
            "exposed_s": round(self.exposed_s, 1),
            "rear_exposed_s": round(self.rear_exposed_s, 1),
            "safe": self.safe,
            "tier": self.tier,
            "arrived": self.arrived,
            "t_arrive": None if not self.arrived else round(self.t_arrive, 1),
            "t_fire": None if self.t_fire is None else round(self.t_fire, 1),
            "t_aimed": None if self.t_aimed is None else round(self.t_aimed, 1),
            "t_hidden": None if self.t_hidden is None else round(self.t_hidden, 1),
            "margin": None if self.margin is None else round(self.margin, 1),
            "end_hidden": self.end_hidden,
            "near": None if math.isinf(self.near) else round(self.near),
            "closer": round(self.closer, 1),
            "pass_near": None if math.isinf(self.pass_near) else round(self.pass_near),
            "hull_gap": None if math.isinf(self.hull_gap) else round(self.hull_gap, 1),
            "length": round(self.length),
            "note": self.note,
            "n_safe": f"{self.n_safe}/{self.n_var}",
            "risk": round(self.risk, 2),
            "min_clear": round(self.min_clear, 1),
            "risky": self.risky,
            "guard_stops": self.guard_stops,
            "stops_mid": self.stops_mid,
        }


class GridPaths:
    """격자 위 최단 경로를 목표별로 미리 계산 (8방향, 모서리 비집기 금지)"""

    def __init__(self, grid):
        self.g, n = grid, grid.n
        free = ~grid.blocked
        ids = np.arange(n * n).reshape(n, n)
        rows, cols, w = [], [], []
        for dx, dz in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a, b = (
                (slice(0, n - dx), slice(max(0, -dz), n - max(0, dz))),
                (slice(dx, n), slice(max(0, dz), n - max(0, -dz))),
            )
            ok = free[a] & free[b]
            if dx and dz:
                ok &= free[b[0], a[1]] & free[a[0], b[1]]
            (
                rows.append(ids[a][ok]),
                cols.append(ids[b][ok]),
                w.append(np.full(int(ok.sum()), math.hypot(dx, dz))),
            )
        r, c, ww = np.concatenate(rows), np.concatenate(cols), np.concatenate(w)
        self.G = csr_matrix((np.r_[ww, ww], (np.r_[r, c], np.r_[c, r])), shape=(n * n, n * n))
        self.free, self.flat = free, free.ravel()
        self.pred = {}

    def cell(self, p):
        return self.g.to_cell(p)

    def nearest_free(self, p, radius=10):
        ix, iz = self.cell(p)
        if self.free[ix, iz]:
            return (ix, iz)
        best = None
        for r in range(1, radius + 1):
            for x in range(max(0, ix - r), min(self.g.n, ix + r + 1)):
                for z in range(max(0, iz - r), min(self.g.n, iz + r + 1)):
                    if self.free[x, z] and (best is None or math.hypot(x - ix, z - iz) < best[0]):
                        best = (math.hypot(x - ix, z - iz), (x, z))
            if best:
                return best[1]
        return None

    def path(self, start, goal):
        """start -> goal 칸 중심들 (없으면 None)"""
        n, gc = self.g.n, self.nearest_free(goal)
        sc = self.nearest_free(start)
        if gc is None or sc is None:
            return None
        gid = gc[0] * n + gc[1]
        if gid not in self.pred:
            self.pred[gid] = dijkstra(
                self.G, directed=False, indices=gid, return_predecessors=True
            )[1]
        pred, cur, out = self.pred[gid], sc[0] * n + sc[1], []
        while cur >= 0 and len(out) < n * n:
            out.append(self.g.to_pos((cur // n, cur % n)))
            if cur == gid:
                return out
            cur = pred[cur]
        return None

    def line_free(self, a, b):
        k = max(2, int(math.dist(a, b) / 0.5) + 1)
        top = self.g.n - 1e-6
        if not (0 <= a[0] < top and 0 <= a[1] < top and 0 <= b[0] < top and 0 <= b[1] < top):
            t = np.linspace(0, 1, k)
            ix = np.clip(np.floor(a[0] + (b[0] - a[0]) * t).astype(int), 0, self.g.n - 1)
            iz = np.clip(np.floor(a[1] + (b[1] - a[1]) * t).astype(int), 0, self.g.n - 1)
            return bool(self.free[ix, iz].all())
        t = STEPS[:k] / (k - 1)  # 맵 안이면 자르기가 필요 없음 (같은 결과, 3배 빠름)
        return bool(
            self.flat[
                (a[0] + (b[0] - a[0]) * t).astype(int) * self.g.n
                + (a[1] + (b[1] - a[1]) * t).astype(int)
            ].all()
        )

    def pull(self, pts):
        """칸 경로 -> 직선으로 보이는 점끼리만 남김"""
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.line_free(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out


def chaikin(pts, k):
    p = [tuple(q) for q in pts]
    for _ in range(k):
        q = [p[0]]
        for a, b in itertools.pairwise(p):
            q += [
                (0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]),
                (0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]),
            ]
        q.append(p[-1])
        p = q
    return p


class Evader:
    def __init__(self, sight=None, boxes=None, map_name=ob.MAP_NAME):
        self.S = sight or si.Sight(map_name)
        self.T = get_terrain()
        self.boxes = boxes or ob.load_boxes(map_name)[0]
        self.places = d.load_places(map_name)
        self.grid = build_grid(MapData("m4", 300, (0, 0), (1, 1), self.boxes), inflate=INFLATE)
        self.gp = GridPaths(self.grid)
        self.gw = GridPaths(
            build_grid(MapData("m4", 300, (0, 0), (1, 1), self.boxes), inflate=WIDE)
        )
        self.B = np.array([[o.x_min, o.x_max, o.z_min, o.z_max] for o in self.boxes])
        self._near = {}
        self._tgt = {}
        self.g_n = self.grid.n

    def warm(self):
        """서버 켤 때 한 번: 진지·들어가는 점별 최단 경로 장을 미리 계산"""
        for cp in self.places["checkpoints"]:
            for _, tgt in self.targets(cp):
                self.gp.path(tgt, tgt), self.gw.path(tgt, tgt)
            (
                self.gp.path((cp["x"], cp["z"]), (cp["x"], cp["z"])),
                self.gw.path((cp["x"], cp["z"]), (cp["x"], cp["z"])),
            )

    # ---------------- 후보 만들기 ----------------
    def targets(self, cp):
        """(들어가는 쪽, 목표 점) 목록: 원의 긴 축 양쪽 끝 바깥 + 곧장 가기"""
        if cp["id"] in self._tgt:
            return self._tgt[cp["id"]]
        c = (cp["x"], cp["z"])
        ax = (1.0, 0.0) if cp["w"] >= cp["h"] else (0.0, 1.0)
        half = max(cp["w"], cp["h"]) / 2
        out = []
        for sg in (1, -1):
            e = None
            for extra in (ENTRY_PAST, 7.0, 4.0):
                q = (c[0] + sg * ax[0] * (half + extra), c[1] + sg * ax[1] * (half + extra))
                if self.gp.free[self.gp.cell(q)]:
                    e = q
                    break
            if e:
                out.append((sg, e))
        self._tgt[cp["id"]] = out + [(0, c)]
        return self._tgt[cp["id"]]

    def _toward(self, p, goal):
        """p 에서 goal 로 가는 최단 경로의 처음 방향 (°, 12칸 앞)"""
        n, gc, (ix, iz) = self.g_n, self.nearest_free(goal), self.gp.cell(p)
        if gc is None or not self.gp.free[ix, iz]:
            return None
        gid, cur = gc[0] * n + gc[1], ix * n + iz
        if gid not in self.gp.pred:
            self.gp.path(p, goal)
        pred = self.gp.pred[gid]
        for _ in range(12):
            if cur == gid or pred[cur] < 0:
                break
            cur = pred[cur]
        q = self.grid.to_pos((cur // n, cur % n))
        return d.bearing(p, q) if math.dist(p, q) > 1 else None

    def nearest_free(self, goal):
        if goal not in self._near:
            self._near[goal] = self.gp.nearest_free(goal)
        return self._near[goal]

    def arc(self, pos, heading, v, goal, side, wait=0.0):
        """지금 속도로 side(+1 오른쪽 / -1 왼쪽)로 돌다가 goal 쪽을 보게 되는 데까지의 점들 (막히면 None)"""
        R = max(v, 7.0) / math.radians(ARC_RATE)
        lag = max(1.0, v * LAG) + wait
        h = math.radians(heading)
        x, z = pos[0] + math.sin(h) * lag, pos[1] + math.cos(h) * lag
        pts, turned, left0 = [pos, (x, z)], 0.0, None
        if not self.gp.line_free(pos, (x, z)):
            return None
        while turned <= ARC_MAX:
            want = self._toward((x, z), goal)
            if want is None:
                return None
            left = (side * (want - heading) - turned) % 360
            if left < ARC_STEP or left > 360 - 2 * ARC_STEP:
                return pts
            if left0 is not None and left > left0 + 180:  # 목표 방향을 지나침
                return pts
            left0 = left
            a = math.radians(ARC_STEP)
            mid = math.radians(heading + side * (turned + ARC_STEP / 2))
            step = 2 * R * math.sin(a / 2)
            q = (x + math.sin(mid) * step, z + math.cos(mid) * step)
            if not self.gp.line_free((x, z), q):
                return None
            x, z = q
            turned += ARC_STEP
            pts.append(q)
        return None

    def routes(self, pos, heading, v, cp, entry, waits=(0.0,), wide=True):
        """후보 경로들: 왼쪽 원호 / 오른쪽 원호 / 곧장 가다 바로 꺾는 길 (가까운 진지는 이게 제일 빠름). 실제로 되는지는 rollout 이 거름"""
        first = dict(self.targets(cp))[entry]
        out = []
        if v < 1.0:  # 서 있음: 제자리에서 돌고 출발
            rt = self._finish_route([pos], cp, entry, wide)
            return [] if rt is None else [rt]
        for side, wait in [(s, w) for w in waits for s in (1, -1)]:
            a = self.arc(pos, heading, v, first, side, wait)
            if a is None:
                continue
            rt = self._finish_route(a, cp, entry, wide)
            if rt is not None and not any(abs(rt.length - o.length) < 1.0 for o in out):
                out.append(rt)
        rt = self.route(pos, heading, v, cp, entry, wide) if 0.0 in waits else None
        if rt is not None and not any(abs(rt.length - o.length) < 1.0 for o in out):
            out.append(rt)
        return out

    def leg(self, a, b, wide):
        """a -> b 길의 점들 (a, b 포함). wide: 장애물에서 WIDE m 띄운 길을 먼저 (양 끝이 좁은 곳이면 거기까지만 붙음)"""
        near = self.gp.path(a, b)
        if near is None:
            return None
        out = self.gp.pull([a] + near[1:-1] + [b]) if len(near) > 2 else [a, b]
        if wide and len(near) > 2:
            far = self.gw.path(a, b)
            if (
                far is not None
                and len(far) > 2
                and self.gp.line_free(a, far[0])
                and self.gp.line_free(far[-1], b)
            ):
                w = [a, *self.gw.pull(far), b]

                def size(q):
                    return sum(math.dist(x, y) for x, y in itertools.pairwise(q))

                if size(w) <= size(out) + LONGER:
                    w = [
                        q
                        for i, q in enumerate(w)
                        if i == 0 or math.dist(q, w[i - 1]) > 1.5 or i == len(w) - 1
                    ]
                    return w
        return out

    def smooth(self, raw):
        """모서리 둥글리기: 장애물 여유를 원래 꺾인 길보다 0.5 m 넘게 잃지 않는 데까지"""
        floor = max(MIN_CLEAR, min(WIDE, d.clearance_min(d._resample(raw), self.boxes)) - 0.5)
        for k in CHAIKIN:
            pts = d._resample(chaikin(raw, k))
            if d.clearance_min(pts, self.boxes) >= floor:
                break
        return pts

    def gap(self, samples):
        """차체 네모(앞뒤 3.5, 옆 1.8 m)가 장애물에 가장 가까워진 거리 (m)"""
        P = np.array([q[1:3] for q in samples], float)
        if len(P) < 2:
            return math.inf
        g = np.gradient(P, axis=0)
        n = np.hypot(g[:, 0], g[:, 1])
        u = g / np.maximum(n, 1e-9)[:, None]
        for i in range(1, len(u)):  # 거의 서 있으면 앞 방향 그대로
            if n[i] < 0.05:
                u[i] = u[i - 1]
        v = np.c_[u[:, 1], -u[:, 0]]
        pts = np.concatenate(
            [
                P + a * u + b * v
                for a in (-HALF_LEN, -1.75, 0.0, 1.75, HALF_LEN)
                for b in (-HALF_WID, HALF_WID)
            ]
            + [P + a * u for a in (-HALF_LEN, HALF_LEN)]
        )
        return d.clearance_min(pts, self.boxes)

    def _finish_route(self, head, cp, entry, wide=True):
        c = (cp["x"], cp["z"])
        wps = [head[-1]] + ([dict(self.targets(cp))[entry]] if entry else []) + [c]
        raw = list(head)
        for a, b in itertools.pairwise(wps):
            leg = self.leg(a, b, wide)
            if leg is None:
                return None
            raw += leg[1:]
        pts = self.smooth(raw)
        s, vv = d._speeds(pts)
        return d.Route(pts, s, vv)

    def route(self, pos, heading, v, cp, entry, wide=True):
        c = (cp["x"], cp["z"])
        wps = [pos]
        anchor = (
            pos[0] + math.sin(math.radians(heading)) * float(np.clip(0.5 * v, *ANCHOR)),
            pos[1] + math.cos(math.radians(heading)) * float(np.clip(0.5 * v, *ANCHOR)),
        )
        if self.gp.free[self.gp.cell(anchor)] and self.gp.line_free(pos, anchor):
            wps.append(anchor)
        if entry:
            wps.append(dict(self.targets(cp))[entry])
        wps.append(c)
        raw = [pos]
        for a, b in itertools.pairwise(wps):
            leg = self.leg(a, b, wide)
            if leg is None:
                return None
            raw += leg[1:]
        pts = self.smooth(raw)
        s, vv = d._speeds(pts)
        return d.Route(pts, s, vv)

    # ---------------- 미리 달려 보기 ----------------
    @staticmethod
    def _drive(F, car, applied, limit, t0=0.0, delay=LAG, res=None):
        """제어(Follower)와 전차 모델을 끝까지 돌림 -> (끝난 시각, [(t, x, z)])"""
        t, samples, moving, sub = t0, [], False, d.TICK / d.SUB
        while t < limit and F.phase != "done":
            cmd = F.step((car.x, car.z), car.h, car.v)
            for k in range(d.SUB):
                car.run(applied if (k + 0.5) * sub < delay else cmd, sub)
                if k % 4 == 3:
                    samples.append((t + (k + 1) * sub, car.x, car.z))
            applied = cmd
            if res is not None and F.phase == "drive":
                if moving and car.v < 1.0:
                    res.stops_mid += 1
                    moving = False
                elif car.v > 5:
                    moving = True
            t += d.TICK
        return t, samples

    def ahead(self, state, cmd, sec=d.TICK, delay=LAG):
        """판단하는 동안(sec) cmd 로 달린 뒤의 상태 + 그 사이 자취. state['last'] = 바로 전에 보낸 명령"""
        car = d.Physics(*state["pos"], heading=state["heading"])
        car.v = state["speed"]
        sub, pre = d.TICK / d.SUB, []
        for k in range(round(sec / sub)):
            car.run(state["last"] if (k + 0.5) * sub < delay else cmd, sub)
            if k % 4 == 3:
                pre.append(((k + 1) * sub, car.x, car.z))
        return {
            "pos": (car.x, car.z),
            "heading": car.h,
            "speed": car.v,
            "last": cmd,
            "pre": pre,
            "t0": sec,
        }

    def _shaky(self, route, cp, state):
        """상태를 조금 흔들어 첫 SHAKE_SEC 초를 달려 봄 -> 서거나 부딪힌 경우의 수"""
        if state["speed"] < 1.0:
            return 0
        bad = 0
        for dh, dv, lag in SHAKE:
            F = d.Follower(
                route,
                self.boxes,
                finish=cp,
                start="drive",
                last=state["last"],
                brake_to_center=True,
            )
            car = d.Physics(*state["pos"], heading=state["heading"] + dh)
            car.v = max(0.0, state["speed"] + dv)
            _, run = self._drive(F, car, state["last"], SHAKE_SEC, 0.0, lag)
            bad += int(
                F.guard_stops > 0
                or d.clearance_min(np.array([q[1:] for q in run]), self.boxes) < HULL
                or self.gap(run) <= 0.0
            )
        return bad

    def _run(self, route, cp, state, delay=LAG, i0=0, to_finish=False):
        """길 하나를 끝까지 미리 달려 봄 (적과 상관없는 부분) -> (Result, 자취)"""
        F = d.Follower(
            route,
            self.boxes,
            finish=cp,
            start="align" if state["speed"] < 1.0 and not to_finish else "drive",
            last=state["last"],
            brake_to_center=not to_finish,
        )
        F.i = i0
        car = d.Physics(*state["pos"], heading=state["heading"])
        car.v = state["speed"]
        res = Result(0, 0)
        t, run = self._drive(F, car, state["last"], HORIZON, state.get("t0", 0.0), delay, res)
        res.arrived = F.phase == "done"
        res.t_arrive = t if res.arrived else math.inf
        res.stop = (car.x, car.z)
        res.guard_stops = F.guard_stops
        res.length = route.length
        if run:
            res.min_clear = d.clearance_min(np.array([q[1:] for q in run]), self.boxes)
            res.hull_gap = self.gap(run)
        return res, state.get("pre", []) + run

    def rollout(
        self,
        route,
        cp,
        state,
        obs,
        delay=LAG,
        drift=ENEMY_DRIFT,
        e_delay=E_DELAY,
        i0=0,
        to_finish=False,
    ):
        """state = dict(pos, heading, speed, last[, pre, t0]) -> Result (cp, entry 는 부르는 쪽이 채움). 시각은 '판단을 시작한 때'부터"""
        res, samples = self._run(route, cp, state, delay, i0, to_finish)
        self._exposure(res, samples, obs, drift, e_delay, to_finish)
        return res

    def _exposure(self, res, samples, obs, drift=ENEMY_DRIFT, e_delay=E_DELAY, to_finish=False):
        """같은 궤적에서: 적 포신이 겨누는 시각, 쏠 수 있는 시각(겨눔 + 보임), 이후 계속 가려지는 시각 (적 위치 후보 전부 합쳐서 보수적으로)"""
        go = (
            obs.yaw if obs.body is None else obs.body
        )  # 달리던 방향 = 차체 방향 (포신은 딴 데를 볼 수 있음)
        ux, uz = math.sin(math.radians(go)), math.cos(math.radians(go))
        t_aimed = t_fire = None
        t_hidden, end_hidden = 0.0, True
        res.near = res.pass_near = math.inf
        res.closer = 0.0
        way = np.array([q[1:3] for q in samples], float) if samples else None
        res.n_safe, res.n_var, risk, res.exposed_s = 0, len(drift), 0.0, 0.0
        res.rear_exposed_s = 0.0
        for dr in drift:
            en = (obs.x + ux * dr, obs.z + uz * dr)
            if res.stop:
                res.near = min(res.near, math.dist(res.stop, en))
            if way is not None:
                gone = np.hypot(way[:, 0] - en[0], way[:, 1] - en[1])
                res.pass_near = min(res.pass_near, float(gone.min()))
                res.closer = max(res.closer, min(FAR, float(gone[0])) - min(FAR, float(gone.min())))
            a, f, h, eh, p = self._exposure_one(res, samples, obs, en, e_delay)
            eh = eh or to_finish  # Finish 로 가는 길은 도착한 자리가 보이는지 안 따짐
            res.n_safe += int(p <= RISK_OK and eh)
            risk += (p if eh else 1.0) / len(drift)
            if a is not None:
                t_aimed = a if t_aimed is None else min(t_aimed, a)
            if f is not None:
                t_fire = f if t_fire is None else min(t_fire, f)
            t_hidden, end_hidden = max(t_hidden, h), end_hidden and eh
        res.risk = risk
        res.t_aimed, res.t_fire, res.t_hidden, res.end_hidden = (
            t_aimed,
            t_fire,
            t_hidden,
            end_hidden,
        )
        res.margin = HORIZON if t_aimed is None else t_aimed - t_hidden

    def _exposure_one(self, res, samples, obs, en, e_delay=E_DELAY):
        yaw, pitch, dt = obs.yaw, obs.pitch, SAMPLE
        t_aimed = t_fire = last_vis = None
        live = 1.0  # 아직 안 쐈을 확률
        n = len(samples)
        if n:
            A = np.array(samples)
            P = A[:, 1:]
            dx, dz = P[:, 0] - en[0], P[:, 1] - en[1]
            H = self.T.heights
            brg = np.degrees(np.arctan2(dx, dz)) % 360
            need = np.degrees(
                np.arctan2(
                    H(P[:, 0], P[:, 1]) + BODY_H - self.T.height(*en) - EYE_H,
                    np.maximum(np.hypot(dx, dz), 1e-3),
                )
            )
            ux, uz = (
                dx / np.maximum(np.hypot(dx, dz), 1e-3) * HALF_LEN,
                dz / np.maximum(np.hypot(dx, dz), 1e-3) * HALF_LEN,
            )
            slope = np.degrees(
                np.arctan2(H(en[0] + ux, en[1] + uz) - H(en[0] - ux, en[1] - uz), 2 * HALF_LEN)
            )  # terrain.pitch_limits 와 같은 계산
            vis = self.S.clear_many(P, en)
            res.exposed_s = max(res.exposed_s, float(vis.sum()) * dt)
            rear = rear_exposed_track_mask(P, en, REAR_HALF_DEG) if n > 1 else np.zeros(n, bool)
            res.rear_exposed_s = max(res.rear_exposed_s, float((vis & rear).sum()) * dt)
            if vis.any():
                last_vis = float(A[np.nonzero(vis)[0][-1], 0])
            lead = np.minimum(np.arange(n) + max(1, round(E_LEAD / dt)), n - 1)
            goal_p = np.clip(need[lead], PITCH_MIN + slope[lead], PITCH_MAX + slope[lead]).tolist()
            sweep = ((brg[lead] - brg + 180) % 360 - 180).tolist()
            reach = (
                (need >= PITCH_MIN + slope - PITCH_SLACK)
                & (need <= PITCH_MAX + slope + PITCH_SLACK)
            ).tolist()
            ahead, brg, need, T, vis = (
                brg[lead].tolist(),
                brg.tolist(),
                need.tolist(),
                A[:, 0].tolist(),
                vis.tolist(),
            )
        for i in range(n):
            if T[i] < E_REACT + e_delay:
                continue
            yaw = (yaw + max(-E_YAW * dt, min(E_YAW * dt, d.adiff(ahead[i], yaw)))) % 360
            pitch += max(-E_DOWN * dt, min(E_UP * dt, goal_p[i] - pitch))
            # 실제 적은 한 틱에 한 번씩 움직이고 우리 속도를 재서 앞을 겨눔 -> 포신은 '지금 방향 ~ 한 틱 앞 방향' 사이에서 왔다갔다 함
            sw, off = sweep[i], d.adiff(yaw, brg[i])
            on = min(0.0, sw) - YAW_TOL <= off <= max(0.0, sw) + YAW_TOL
            if reach[i] and on and abs(need[i] - pitch) <= PITCH_TOL:
                if t_aimed is None:
                    t_aimed = T[i]
                if vis[i]:  # 적은 한 틱에 한 번 쏠지 정함
                    w = min(0.95, 2 * YAW_TOL / (abs(sw) + 2 * YAW_TOL))
                    live *= (1 - w) ** (dt / d.TICK)
                    if t_fire is None and live < 0.5:
                        t_fire = T[i]
        end_hidden = True
        if res.arrived and res.stop:
            sx, sz = res.stop
            vx, vz = en[0] - sx, en[1] - sz
            ln = math.hypot(vx, vz) or 1.0
            end_hidden = not self.S.clear_many(
                [(sx - vz / ln * o, sz + vx / ln * o) for o in (-1.5, 0.0, 1.5)], en
            ).any()
        return t_aimed, t_fire, (0.0 if last_vis is None else last_vis + dt), end_hidden, 1 - live

    # ---------------- 판단 ----------------
    def prepare(self, state, original=None):
        """적과 상관없는 부분: 후보 길을 만들고 끝까지 달려 봄 (도착 빠른 순). original = (route, finish, 진행 번호): 원래 길도 같이"""
        items = []
        for cp in self.places["checkpoints"]:
            good, had = False, []
            for waits, wide in (((0.0,), True), ((0.0,), False), (WAITS, True)):
                if good or (waits is WAITS and state["speed"] < 1.0):
                    break
                for entry, _ in self.targets(cp):
                    for rt in self.routes(
                        state["pos"], state["heading"], state["speed"], cp, entry, waits, wide
                    ):
                        if (entry, round(rt.length)) in had:  # 띄운 길과 좁은 길이 같은 길
                            continue
                        had.append((entry, round(rt.length)))
                        r, samples = self._run(rt, cp, state)
                        r.cp, r.entry = cp["id"], entry
                        if r.drives_ok:
                            r.shaky = self._shaky(rt, cp, state)
                        good = good or r.drives_ok
                        items.append((r, rt, samples))
        items.sort(key=lambda c: c[0].t_arrive)
        org = (
            None
            if original is None
            else self._run(original[0], original[1], state, i0=original[2], to_finish=True)
        )
        return {"state": state, "items": items, "original": org}

    def renew(self, prep, state):
        """셀44-21: 조금 지난 준비를 지금 자리에서 다시 씀 (길은 그대로, 달려 보기만 새로). 새로 준비하는 것보다 훨씬 빠름"""
        items, n = [], {}
        for r0, rt, _ in sorted(prep["items"], key=lambda c: (not c[0].drives_ok, c[0].t_arrive)):
            if not (r0.drives_ok or r0.risky) or n.get(r0.cp, 0) >= 2:
                continue
            n[r0.cp] = n.get(r0.cp, 0) + 1
            cp = next(c for c in self.places["checkpoints"] if c["id"] == r0.cp)
            i0 = int(
                np.argmin(
                    np.hypot(rt.pts[:80, 0] - state["pos"][0], rt.pts[:80, 1] - state["pos"][1])
                )
            )
            r, samples = self._run(rt, cp, state, i0=i0)
            r.cp, r.entry, r.shaky = r0.cp, r0.entry, r0.shaky
            items.append((r, rt, samples))
        items.sort(key=lambda c: c[0].t_arrive)
        return {"state": state, "items": items, "original": None}

    def decide(self, prep, obs, drift=ENEMY_DRIFT, e_delay=E_DELAY):
        """
        prepare 결과 + 인식 결과 -> dict(best=Result, route, results, stay=원래 길 Result|None, ms)
        불리한지는 aim.judge 가 먼저 정함 -> 여기 오면 늘 진지를 고름 (stay 는 기록용). 도착 빠른 순으로 보다가 여유 있게 안전한 게 나오면 그게 답
        """
        t0 = time.perf_counter()

        def ms():
            return (time.perf_counter() - t0) * 1000

        stay = None
        if prep["original"] is not None:
            stay, samples = prep["original"]
            self._exposure(stay, samples, obs, drift, e_delay, to_finish=True)
        done = []
        for r, rt, samples in prep["items"]:
            self._exposure(r, samples, obs, drift, e_delay)
            done.append((r, rt))
            if r.tier == 0 and r.rank == 0:
                break
        done.sort(key=lambda c: c[0].key())
        best, route = done[0] if done else (None, None)
        return {
            "best": best,
            "route": route,
            "results": [r for r, _ in done],
            "stay": stay,
            "ms": ms(),
        }

    def plan(self, state, obs, current=None, original=None, drift=ENEMY_DRIFT, e_delay=E_DELAY):
        """준비 + 판정을 한 번에. current = (route, cp, 진행 번호): 지금 가고 있는 진지 길. 안전하면 다른 길은 안 봄"""
        t0 = time.perf_counter()
        stay = None
        if current is not None:
            rt, cp, i0 = current
            stay = self.rollout(rt, cp, state, obs, i0=i0, drift=drift, e_delay=e_delay)
            stay.cp = cp["id"]
            if stay.tier <= 1:
                return {
                    "best": stay,
                    "route": rt,
                    "results": [],
                    "stay": stay,
                    "ms": (time.perf_counter() - t0) * 1000,
                }
        out = self.decide(self.prepare(state, original), obs, drift, e_delay)
        out["stay"] = stay or out["stay"]
        out["ms"] = (time.perf_counter() - t0) * 1000
        return out
