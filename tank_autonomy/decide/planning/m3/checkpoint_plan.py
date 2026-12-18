# ============================================================
# 셀41-5: tank_autonomy/decide/planning/m3/checkpoint_plan.py  (M3 진지 방식: 적에게 다시 안 드러나고 '정해 둔 진지 좌표'까지 가기)
#  - 왜 필요한가
#      지금까지 M3는 '적에게 안 보이는 아무 칸'에 들어가면 성공 (셀39). 진지 좌표는 쓰지 않았음
#      -> 규칙 변경: 진지 = 지정한 오브젝트 한 종류(지금은 바위) 옆에 미리 정해 둔 좌표
#         성공 = 진지 좌표 2 m 안에 정지 + 적 발사 0발 + 시야를 한 번 끊은 뒤 차체가 다시 안 보임
#  - 구성
#      load_checkpoints : 진지 좌표 읽기 (data/maps/<맵>_checkpoints.json)
#      control          : 한 틱 명령 (경로 따라가기 + 꺾는 점·진지 앞에서 미리 STOP)
#      rollout          : 같은 control 로 끝까지 미리 돌려보기 (계획 평가 = 실제 주행과 같은 규칙)
#      CheckpointPlanner: 이 적에게 안 보이는 진지 + 가장 적게 드러나는 경로 고르기
#  - 경로 찾기: (칸, 시야를 끊었나) 두 겹 Dijkstra
#      끊기 전: 보이는 칸은 비용 EXPOSE_W배 더 / 끊은 뒤: 폭 전체가 숨는 칸(hidden3)으로만 이동 = 재노출 금지
#  - '시야를 끊음' = 전차 폭 9점 모두 안 보이는 첫 순간 (duel.VisField.hidden3)
#  - 41-1에서 바뀐 점 (R332 실제 시험: 안 들키고 갈 길이 없는 판에서 220 m 밖 12번으로 출발했다 맞음)
#      a) 규칙 순서: 1) 안 들키고 진지 도착  2) 들키더라도 안 맞고 가장 빨리 엄폐되는 진지 도착  3) 둘 다 없으면 계획 없음
#         (계획 없음 = 부르는 쪽이 '안 맞고 숨기'를 계속함)
#      b) 2)를 위해 시야를 따지지 않는 최단 경로 후보도 만듦 (_search plain)
#      c) revalidate: 계산하는 동안 전차가 움직였으므로, 쓰기 직전에 지금 상태에서 다시 흉내 내 봄
#  - 41-2에서 바뀐 점 (규칙: 진지에 도착해야만 성공 / 실제 시험 R45093 가다 들켜 피격, R48564 6 m 남기고 45초 초과)
#      d) 후보 경로 3종: 재노출 금지(hidden) / 드러나는 구간이 가장 짧은 우회로(soft) / 최단(plain), 진지도 8곳까지
#      e) banned: 가다가 들킬 뻔한 자리(부르는 쪽이 알려 줌) 둘레 BAN_R m 는 피해서 다시 계산
#      f) exposure_ahead: 주행 중 매 틱 부름. 이대로 가면 들키는 자리(또는 맞는 계획)인지 미리 봄
#  - 41-3에서 바뀐 점 (실제 시험 R48564: 40 m 옆 5번을 두고 190 m 밖 14번까지 122초)
#      g) 원인: 5번까지 칸 경로는 174칸 전부 숨는 길인데, 직선으로 한 번에 펴서 3.7초 노출 -> '들키는 길'로 강등
#      h) 고침: 적당히 편 뒤(BEND_SPANS), 흉내 내서 들키는 구간만 칸 경로를 따라 다시 꺾음 (_bent) -> 5번 63초
#  - 41-4에서 바뀐 점 (시뮬레이터 영상 R48564: 38 m 앞 8번을 두고 91 m 떨어진 5번으로 감 + 계산하느라 오래 서 있음)
#      i) 원인: 8번 길은 차체 끝만 0.9초 비치는데(중심은 안 보임 = 적이 못 쏨) '들키는 길'이라 안 들키는 길에 무조건 짐
#         (41-5 k: 진지에 와서 2 m 안으로 맞추느라 몇 초씩 씀 -> ARRIVE_ZONE 안 + 선 자리에서 차체 전체가 안 보이면 도착.
#          거리만 넓히면 바위 밖 보이는 자리에서 서는 판이 있었음 (R43981) -> 숨는 조건을 같이 검)
#         고침: 끊은 뒤 중심이 한 번도 안 보이고 차체 끝만 EDGE_OK_S 초 이하면 brief -> 도착 시간 + EDGE_PENALTY 로 같이 경쟁
#      (41-5 k 는 이 목록 아래)
#      j) 계산 중 같은 자리의 시야·지형 조회가 반복됨 -> 결과를 기억해 둠 (_MemoVis, _MemoTerrain, 값은 그대로)
# ============================================================
import heapq
import itertools
import json
import math
import time
from dataclasses import dataclass

from tank_autonomy.decide.planning.common.astar import NEIGHBORS
from tank_autonomy.decide.planning.common.smoothing import line_free
from tank_autonomy.decide.planning.common.terrain import ROOT
from tank_autonomy.decide.planning.m3 import duel

ARRIVE_TOL = 2.0  # 도착 판정: 진지 좌표에서 이 거리 안에 정지
ARRIVE_ZONE = (
    5.0  # 도착 판정 2: 이 거리 안이라도 차체 전체가 안 보이는 자리에 정지하면 도착 (41-5 k)
)
STOP_AIM = 1.2  # 제어 목표: 이 안에 들어오면 STOP (판정보다 안쪽)
STOPPED = 0.5
EXPOSE_W = 4.0  # 시야를 끊기 전, 덜 숨은 칸 1 m의 추가 비용
EDGE_W = (
    3.0  # 숨는 칸이라도 그림자 가장자리면 추가 비용 (실제 경로는 1 m 안팎 벗어남 -> 안쪽 길을 먼저)
)
MAX_COST = 400.0
TRY_GOALS = 8  # 경로 비용이 작은 진지부터 이 수만큼 미리 돌려봄
RUN_LIMIT = 120.0  # 미리 돌려보기 최대 시간 (초). 먼 진지는 정상 주행도 40초를 넘음 (41-2)
SOFT_MAX_COST = 1500.0
BAN_R = 4.0  # 들킬 뻔한 자리 둘레 이만큼은 경로에서 뺌
BEND_SPANS = (24, 14)  # 다시 꺾기 후보: 처음에 한 번에 펴는 최대 칸 수
BEND_TRIES = 12
EDGE_OK_S = 2.0  # 차체 끝만 비치는 시간이 이 이하면 '잠깐' (41-4 i)
EDGE_PENALTY = 5.0  # 잠깐 비치는 길에 더하는 벌점 (초): 비슷하게 걸리면 안 들키는 길을 고름
GUARD_T = 1.7  # 안 들키는 계획: 주행 중 이만큼 앞까지 확인 (한 틱 + 명령 반영 + 제동)
SHARP = 25.0  # 경로점에서 이 각도 넘게 꺾이면 그 앞에서 속도를 죽임
TICK = duel.TICK


def load_checkpoints(map_name="near_map"):
    d = json.loads(
        (ROOT / "data" / "maps" / f"{map_name}_checkpoints.json").read_text(encoding="utf-8")
    )
    return [(int(c["id"]), (float(c["x"]), float(c["z"]))) for c in d["checkpoints"]]


@dataclass
class CPPlan:
    cp_id: int
    goal: tuple
    waypoints: list
    reverse: bool
    t_cut: float = None  # 예상: 시야를 끊는 시각
    t_arrive: float = None  # 예상: 진지 도착 시각
    t_fire: float = None  # 예상: 적 발사 시각 (None = 못 쏨)
    reexposed: bool = False  # 예상: 끊은 뒤 다시 드러나나
    ok: bool = False  # 예상: 성공 조건을 모두 만족하나
    brief: bool = False  # 예상: 차체 끝만 잠깐 비침 (중심은 안 보임)

    @property
    def label(self):
        return f"진지 {self.cp_id}번 ({self.goal[0]:.0f},{self.goal[1]:.0f}) {'후진' if self.reverse else '전진'}"


def arrived(st, cmd, goal, vf):
    """도착했나: 멈춰 있고, 진지 2 m 안이거나 / 5 m 안이면서 차체 전체가 숨는 자리 (41-5 k)"""
    if abs(st.speed) >= STOPPED or cmd != "STOP":
        return False
    p = (st.x, st.z)
    d = math.dist(p, goal)
    return d <= ARRIVE_TOL or (d <= ARRIVE_ZONE and vf.hidden3(p))


def can_stop_here(st, goal, vf):
    """5 m 안이고, 지금 STOP 했을 때 멈출 때까지 지나는 자리가 모두 숨는 곳인가 (41-5 k)"""
    p = (st.x, st.z)
    if math.dist(p, goal) > ARRIVE_ZONE:
        return False
    v = st.speed
    run = abs(v) * TICK + v * v / (2 * duel.BRAKE_DEC)  # 명령이 먹기까지 + 제동 거리
    h = math.radians(st.heading)
    s = 1.0 if v >= 0 else -1.0
    n = math.ceil(run / 0.5)
    pts = [
        (p[0] + s * math.sin(h) * run * i / max(n, 1), p[1] + s * math.cos(h) * run * i / max(n, 1))
        for i in range(n + 1)
    ]
    return math.dist(pts[-1], goal) <= ARRIVE_ZONE and all(vf.hidden3(q) for q in pts)


def control(st, plan, wi):
    """한 틱 명령 -> (W/S/STOP/A/D, 세기, 경로점 번호). 서버 주행과 rollout 이 같이 씀"""
    wps = plan.waypoints
    p = (st.x, st.z)
    last = len(wps) - 1
    wi = min(max(wi, 1 if last > 0 else 0), last)

    def turn_at(i):
        if i >= last or i == 0:
            return 0.0
        return abs(
            duel._adiff(duel._bearing(wps[i], wps[i + 1]), duel._bearing(wps[i - 1], wps[i]))
        )

    while wi < last and math.dist(p, wps[wi]) <= (1.5 if turn_at(wi) > SHARP else 3.0):
        wi += 1
    tgt = wps[wi]
    d = math.dist(p, tgt)
    if wi == last and d <= STOP_AIM:
        return "STOP", 1.0, wi
    rev = plan.reverse
    brg = duel._bearing(p, tgt)
    if wi == last and d < 5.0:  # 진지 바로 앞: 덜 돌려도 되는 쪽으로 (조금 지나쳤으면 되돌아옴)
        rev = abs(duel._adiff(brg, st.heading)) > 90.0
    err = duel._adiff(brg, (st.heading + 180.0) % 360 if rev else st.heading)
    v = st.speed
    tol = 8.0 if d < 8.0 else 12.0
    if abs(v) > 1.0:
        tol = max(tol, 20.0)
    if abs(err) > tol:
        if abs(v) > STOPPED:
            return "STOP", 1.0, wi
        return ("D" if err > 0 else "A"), max(0.1, min(1.0, abs(err) / (duel.TURN_RATE * TICK))), wi
    want = "S" if rev else "W"
    if (want == "S" and v > STOPPED) or (want == "W" and v < -STOPPED):
        return "STOP", 1.0, wi
    if (wi == last or turn_at(wi) > SHARP) and abs(
        v
    ) > STOPPED:  # 한 틱 더 가속하면 설 자리를 지나치나
        acc = duel.REV_ACC if rev else duel.FWD_ACC
        u = abs(v)
        need = u * TICK + 0.5 * acc * TICK**2 + (u + acc * TICK) ** 2 / (2 * duel.BRAKE_DEC)
        if need > d + 0.5:
            return "STOP", 1.0, wi
    return want, 1.0, wi


def rollout(start, plan, vf, wi=1, limit=RUN_LIMIT):
    """계획대로 끝까지 -> (궤적 [(t,x,z)], 끊은 시각, 재노출?, 도착 시각)"""
    st = duel.TankState(start.x, start.z, start.heading, start.speed, start.cmd)
    hard = getattr(vf, "hard", None)
    dt, per_tick = duel.DT, round(TICK / duel.DT)
    traj, t_cut, reexp, k, cmd, w = [], None, False, 0, "STOP", 1.0
    while k * dt <= limit:
        t = k * dt
        p = (st.x, st.z)
        traj.append((t, st.x, st.z))
        if vf.hidden3(p):
            if t_cut is None:
                t_cut = t
        elif t_cut is not None:
            reexp = True
        if arrived(st, cmd, plan.goal, vf):
            return traj, t_cut, reexp, t
        if k % per_tick == 0:
            cmd, w, wi = control(st, plan, wi)
            if can_stop_here(st, plan.goal, vf):
                cmd, w = "STOP", 1.0
        v0 = st.speed
        if cmd == "W":
            st.speed = (
                min(duel.FWD_MAX, v0 + duel.FWD_ACC * dt)
                if v0 >= 0
                else min(0.0, v0 + duel.COAST_DEC * dt)
            )
        elif cmd == "S":
            st.speed = (
                max(-duel.REV_MAX, v0 - duel.REV_ACC * dt)
                if v0 <= 0
                else max(0.0, v0 - duel.COAST_DEC * dt)
            )
        else:
            st.speed = (
                max(0.0, v0 - duel.BRAKE_DEC * dt) if v0 > 0 else min(0.0, v0 + duel.BRAKE_DEC * dt)
            )
            if cmd in ("A", "D") and abs(st.speed) < STOPPED:
                st.heading = (
                    st.heading + (1 if cmd == "D" else -1) * duel.TURN_RATE * w * dt
                ) % 360
        h = math.radians(st.heading)
        vm = (v0 + st.speed) / 2
        nx, nz = st.x + vm * dt * math.sin(h), st.z + vm * dt * math.cos(h)
        if hard is None or not duel._hard_at(hard, nx, nz) or duel._hard_at(hard, st.x, st.z):
            st.x, st.z = nx, nz
        else:
            st.speed = 0.0
        k += 1
    return traj, t_cut, reexp, None


def exposure_ahead(st, plan, wi, D, enemy):
    """
    지금 상태에서 plan 대로 계속 가면 문제가 생기나 -> 문제가 되는 첫 자리 (x, z), 괜찮으면 None
      안 들키는 계획: GUARD_T 초 안에 차체가 조금이라도 보이는 자리 / 들켜도 되는 계획: 도착 전에 적이 쏘는 자리
    """
    if plan.ok or plan.brief:
        safe = (
            D.vf.hidden3 if plan.ok else (lambda q: not D.vf.visible(q))
        )  # 잠깐 비치는 계획은 중심 기준
        traj = rollout(st, plan, D.vf, wi, limit=GUARD_T)[0]
        for _, x, z in traj:
            if not safe((x, z)):
                return (x, z)
        return None
    traj = rollout(st, plan, D.vf, wi)[0]
    t_fire = duel.enemy_chase(traj, enemy, D.vf, D.T)
    if t_fire is None:
        return None
    return next(((x, z) for t, x, z in traj if t >= t_fire), traj[-1][1:])


def plan_job(D, st, enemy, checkpoints, banned=()):
    """한 번 계산 -> (후보 목록, info)"""
    C = CheckpointPlanner(D, checkpoints, banned)
    C.plan(st, enemy)
    return C.plans, C.info


_REMOTE = {}


def plan_remote(enemy_pos, obs, grid, st=None, enemy=None, checkpoints=None, banned=()):
    """별도 process 에서 부르는 입구. 시야 지도는 적 자리별로 한 번만 만듦 / st 없이 부르면 준비만 함"""
    key = (round(enemy_pos[0], 1), round(enemy_pos[1], 1), len(obs))
    if key not in _REMOTE:
        _REMOTE.clear()
        _REMOTE[key] = duel.DuelPlanner(enemy_pos, obs, grid)
    return None if st is None else plan_job(_REMOTE[key], st, enemy, checkpoints, banned)


class _MemoVis:
    """VisField 와 같은 답을 하되, 물어본 자리는 기억 (41-4 j)"""

    def __init__(self, vf):
        self._vf, self._h, self._v = vf, {}, {}

    def __getattr__(self, k):
        return getattr(self._vf, k)

    def hidden3(self, p):
        v = self._h.get(p)
        if v is None:
            v = self._h[p] = self._vf.hidden3(p)
        return v

    def visible(self, p):
        v = self._v.get(p)
        if v is None:
            v = self._v[p] = self._vf.visible(p)
        return v


class _MemoTerrain:
    def __init__(self, T):
        self._T, self._n = T, {}

    def __getattr__(self, k):
        return getattr(self._T, k)

    def need_pitch(self, a, b):
        key = (a, b)
        v = self._n.get(key)
        if v is None:
            v = self._n[key] = self._T.need_pitch(a, b)
        return v


class CheckpointPlanner:
    """DuelPlanner(시야 지도·격자·몸통 칸)를 받아서, 진지와 경로를 고름"""

    def __init__(self, D, checkpoints, banned=()):
        self.D, self.vf, self.grid = D, _MemoVis(D.vf), D.grid
        self.T = _MemoTerrain(D.T)
        self.cps = list(checkpoints)
        self.banned = [tuple(b) for b in banned]
        self._h, self._deep = {}, {}
        self.info = {}

    def _edge(self, c):
        """숨는 칸 c 둘레 2 m(앞뒤좌우) 중 안 숨는 칸이 있나"""
        v = self._deep.get(c)
        if v is None:
            v = self._deep[c] = not all(
                self._hid((c[0] + a, c[1] + b)) for a, b in ((2, 0), (-2, 0), (0, 2), (0, -2))
            )
        return v

    def _hid(self, c):
        v = self._h.get(c)
        if v is None:
            v = self._h[c] = self.vf.hidden3(self.grid.to_pos(c))
        return v

    def _search(self, start, goals, mode="hidden"):
        """goals: {칸: 진지 번호} -> {진지 번호: (비용, 칸 경로, 끊는 칸의 순번)} / mode = hidden, soft, plain (41-2 d)"""
        free = mode != "hidden"
        max_cost = SOFT_MAX_COST if mode == "soft" else MAX_COST
        g, hard = self.grid, self.vf.hard
        s = g.to_cell(start)
        h0 = free or self.vf.hidden3(start)
        s0 = (s, h0)
        cost, parent, out = {s0: 0.0}, {}, {}
        q = [(0.0, s0)]
        while q and len(out) < min(TRY_GOALS, len(goals)):
            gc, node = heapq.heappop(q)
            if gc > cost.get(node, math.inf):
                continue
            if gc > max_cost:
                break
            c, h = node
            if h and c in goals and goals[c] not in out:
                path, n = [node], node
                while n in parent:
                    n = parent[n]
                    path.append(n)
                path.reverse()
                out[goals[c]] = (
                    gc,
                    [x[0] for x in path],
                    next(i for i, x in enumerate(path) if x[1]),
                )
            for dx, dz, step in NEIGHBORS:
                nc = (c[0] + dx, c[1] + dz)
                if not g.in_bounds(nc):
                    continue
                if g.is_blocked_cell(nc):
                    # 출발점이 5 m 여유 칸 안이면, 근처에서는 몸통 기준으로 빠져나오는 것을 허용 (39-7과 같은 생각)
                    p = g.to_pos(nc)
                    if not (
                        g.is_blocked_cell(s)
                        and math.dist(p, start) <= duel.FREE_R
                        and not duel._hard_at(hard, *p)
                    ):
                        continue
                if (
                    dx
                    and dz
                    and (
                        duel._hard_at(hard, *g.to_pos((c[0] + dx, c[1])))
                        or duel._hard_at(hard, *g.to_pos((c[0], c[1] + dz)))
                    )
                ):
                    continue
                if self.banned:
                    p = g.to_pos(nc)
                    if math.dist(p, start) > 2.0 and any(
                        math.dist(p, b) <= BAN_R for b in self.banned
                    ):
                        continue
                nh = free or self._hid(nc)
                if h and not nh:
                    continue
                if mode == "soft":
                    extra = (
                        EDGE_W
                        if self._hid(nc) and self._edge(nc)
                        else 0.0
                        if self._hid(nc)
                        else EXPOSE_W
                    )
                elif mode == "plain":
                    extra = 0.0
                else:
                    extra = (
                        EXPOSE_W if not (h or nh) else (EDGE_W if nh and self._edge(nc) else 0.0)
                    )
                ng = gc + step * (1.0 + extra)
                nn = (nc, h or nh)
                if ng < cost.get(nn, math.inf):
                    cost[nn], parent[nn] = ng, node
                    heapq.heappush(q, (ng, nn))
        return out

    def _clear(self, a, b, hidden):
        if not (line_free(self.grid, a, b) or duel._seg_hard_free(self.vf.hard, a, b)):
            return False
        if not hidden:
            return True
        n = max(1, int(math.dist(a, b)))
        return all(
            self.vf.hidden3((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
            for k in range(n + 1)
        )

    def _smooth(self, pts, hidden):
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._clear(pts[i], pts[j], hidden):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _smooth_short(self, pts):
        """soft 경로 펴기: 한 번에 12칸까지만 (멀리 펴면 숨는 쪽으로 돌아간 모양이 없어짐)"""
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = min(len(pts) - 1, i + 12)
            while j > i + 1 and not self._clear(pts[i], pts[j], False):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _bent(self, pts, st, goal, span):
        """칸 경로 pts 를 span 칸까지만 펴고, 흉내에서 (한 번 숨은 뒤) 들키는 구간을 반씩 쪼개 칸 경로 쪽으로 되돌림 (41-3 h)"""
        hid = [self.vf.hidden3(q) for q in pts]
        idx, i = [0], 0
        while i < len(pts) - 1:
            j = min(len(pts) - 1, i + span)
            while j > i + 1 and not self._clear(pts[i], pts[j], all(hid[i : j + 1])):
                j -= 1
            idx.append(j)
            i = j
        for _ in range(BEND_TRIES):
            wps = [pts[n] for n in idx]
            traj = rollout(st, CPPlan(0, goal, wps, False), self.vf)[0]
            split, cut = None, False
            for _, x, z in traj:
                if self.vf.hidden3((x, z)):
                    cut = True
                elif cut:
                    m = min(range(len(pts)), key=lambda n: math.dist(pts[n], (x, z)))
                    split = next(
                        (
                            (a + b) // 2
                            for a, b in itertools.pairwise(idx)
                            if a <= m <= b and b - a > 1
                        ),
                        None,
                    )
                    if split is not None:
                        break
            if split is None:
                break
            idx = sorted(set(idx + [split]))
        return [pts[n] for n in idx]

    def _score(self, pl, st, enemy):
        """pl 을 st 에서 흉내 내 예상값을 채움 -> (등급, 도착 시각). 등급 0 = 안 들키고 도착 / 1 = 안 맞고 도착 / 2 = 못 씀"""
        traj, pl.t_cut, pl.reexposed, pl.t_arrive = rollout(st, pl, self.vf)
        pl.t_fire = duel.enemy_chase(traj, enemy, self.vf, self.T)
        pl.ok = (
            pl.t_arrive is not None
            and pl.t_cut is not None
            and not pl.reexposed
            and pl.t_fire is None
        )
        pl.brief = False
        if pl.ok:
            return 0, pl.t_arrive
        if pl.t_arrive is not None and pl.t_fire is None and pl.t_cut is not None:
            after = [(x, z) for t, x, z in traj if t >= pl.t_cut]
            edge = sum(duel.DT for q in after if not self.vf.hidden3(q))
            if edge <= EDGE_OK_S and not any(self.vf.visible(q) for q in after):
                pl.brief = True
                return 0, pl.t_arrive + EDGE_PENALTY
        if pl.t_arrive is not None and pl.t_fire is None:
            return 1, pl.t_arrive
        return 2, 999.0

    def revalidate(self, plans, st, enemy):
        """계산해 둔 후보들을 '지금' 상태에서 다시 평가 -> 가장 좋은 CPPlan, 쓸 게 없으면 None (41-1 c)"""
        best, key = None, (2, 999.0)
        pos = (st.x, st.z)
        for old in plans:
            wps = [pos] + list(old.waypoints[1:])
            if not self._clear(pos, wps[1], False):
                continue
            pl = CPPlan(old.cp_id, old.goal, wps, old.reverse)
            k = self._score(pl, st, enemy)
            if k[0] < 2 and k < key:
                best, key = pl, k
        return best

    def plan(self, st, enemy):
        """-> CPPlan 또는 None. self.plans = 쓸 만한 후보 전부(좋은 순), self.info 에 왜 그렇게 됐는지 남김"""
        t0 = time.perf_counter()
        pos = (st.x, st.z)
        self.plans = []
        hidden = [
            (i, p) for i, p in self.cps if self.vf.hidden3(p) and not self.grid.is_blocked_pos(p)
        ]
        self.info = {"hidden_cps": [i for i, _ in hidden]}
        if not hidden:
            self.info["why"] = "이 적에게 안 보이는 진지가 없음"
            return None
        goals = {self.grid.to_cell(p): i for i, p in hidden}
        where = dict(hidden)
        cands, seen = [], set()
        for mode in ("hidden", "soft", "plain"):
            for i, (_, cells, k) in self._search(pos, goals, mode).items():
                pts = [self.grid.to_pos(c) for c in cells]
                pts[0] = pos
                if len(pts) == 1:
                    pts.append(where[i])
                else:
                    pts[-1] = where[i]
                if mode != "hidden":
                    wps = self._smooth(pts, False) if mode == "plain" else self._smooth_short(pts)
                else:
                    k = min(k, len(pts) - 1)
                    wps = self._smooth(pts[: k + 1], False) + self._smooth(pts[k:], True)[1:]
                if len(wps) == 1:
                    wps.append(where[i])
                options = [wps]
                if mode != "plain" and len(pts) > 2:
                    options += [self._bent(pts, st, where[i], span) for span in BEND_SPANS]
                for wps in options:
                    if (i, tuple(wps)) in seen:
                        continue
                    seen.add((i, tuple(wps)))
                    for rev in (False, True):
                        pl = CPPlan(i, where[i], wps, rev)
                        cands.append((self._score(pl, st, enemy), pl))
        cands.sort(key=lambda x: x[0])
        self.plans = [pl for _, pl in cands[:6]]
        best = cands[0][1] if cands and cands[0][0][0] < 2 else None
        self.info["ms"] = round((time.perf_counter() - t0) * 1000)
        self.info["why"] = (
            "진지까지 갈 경로가 없음"
            if not cands
            else "안 맞고 닿을 수 있는 진지가 없음"
            if best is None
            else "안 들키고 도착 가능"
            if best.ok
            else "차체 끝만 잠깐 비치고 도착 가능"
            if best.brief
            else "들키지만 안 맞고 도착 가능"
        )
        return best
