# ============================================================
# 셀49-5/49-6: tank_autonomy/decide/planning/m5/watcher.py  (M5 핵심: 적이 바라보는 방향을 보고 우리 경로를 바꿈, 제한 시간 안에서)
#  - 사용자 새 정의 (2026-12-22)
#      우리는 최단경로로 가되 적 영역엔 안 들어감. 적 포신 각도는 모르고 '적이 바라보는 방향(차체)' 만 앎
#      제한 시간 = 순수 최단경로 시간 x 1.5 (숨어서 천천히 가는 것 막기). 시간 = 길이 / 실측 평균 속도 7.4 m/s (lab.OUR_V)
#  - 입력 lv: tank_autonomy/decide/planning/m5/risk.levels_facing
#      L1 = 적이 바라보는 방향 ±60° 안 + 보임 + 사거리 안 / L2 = 포탑을 2초 더 돌리면 / L3 = 그 밖
#      적이 가려진 지 2초 안이면 마지막으로 본 값 + 퍼짐, 2초 넘으면 None (방향 모름 -> 고정 위험 길 그대로)
#  - 판단 (틱마다)
#      1) 처음 길 = static_w 0 이면 최단경로 (사용자 정의), 0 보다 크면 고정 위험 회피 길. 제한 시간을 넘으면 최단경로
#      2) 앞으로 갈 길 NEAR m 안에 L1·L2 칸 -> 길을 다시 찾음 (REPLAN_GAP 초 간격). 새 길로 제한 시간을 넘으면 안 바꿈
#         단 (셀49-8) 이미 위험 칸 안이거나 위험이 MIN_AHEAD m 안이면 안 바꿈, 새 길이 TURN_MAX° 넘게 꺾이거나 위험이 GAIN 배 넘게 남으면 안 씀
#      3) 새 길에도 앞 LOOK m 안에 L1 이 남고 지금 자리는 L1 이 아니면 -> 서서 기다림 (WAIT_MAX 초, 제한 시간 여유가 MARGIN 초 남을 때까지만)
#      4) 지금 자리가 L1 이면 -> 서지 않고 그대로 감
#  - 셀49-9 (사용자 2026-12-23: 'L1 에 안 걸리는 게 목표, 멀리서 적 방향을 보고 움직여야')  far=True (기본)
#      a) 적이 보이면 거리와 상관없이(사거리 밖이어도) 남은 길 '전체'의 L1·L2 를 봄 (예전: 앞 35 m 만 -> 사거리에 들어가서야 L1 을 앎)
#      b) 길을 다시 찾을 때 위험 비용을 맵 전체 칸에 씀. 새 길은 L1 칸 수가 줄면 씀 (같으면 위험 합이 GAIN 배 이하일 때)
#      c) 피할 길이 없으면 L1 앞 '마지막 엄폐 칸'(시선·사거리 밖 = 단계 0)에서 서서 적이 돌아설 때까지 기다림 (SAFE_LOOK m 안에 L1 이 있을 때)
#         엄폐 칸이 없으면 L3 칸에서는 LOOK m 앞 L1 일 때 섬. L2 칸에서는 서지 않음 (포탑 2초면 닿음)
#  - 시뮬레이터 실행(experiments/planning/m5/enemy_m5_run --drive watch)과 실험(experiments/planning/m5/lab mode=watch)이 같은 판단을 씀
# ============================================================
import numpy as np

NEAR = 35.0
LOOK = 15.0
REPLAN_GAP = 1.0
WAIT_MAX = 8.0  # 셀49-9: 6 -> 8 (엄폐 칸에서 적이 돌아설 때까지)
EXPO = 0.01  # 셀49-9: 고정 노출 (적 영역 자리 중 이 칸을 보고 맞힐 수 있는 비율) 이 이보다 크면 '노출 칸'
WAIT_UNK = 6.0  # 셀49-9: 적 방향을 모를 때 노출 구간 바로 앞 엄폐 칸에서 적이 보일 때까지 기다리는 최대 시간
SAFE_LOOK = 40.0  # 셀49-9: 이 거리 안에 L1 이 있으면 '마지막 엄폐 칸'에서 멈춤
CLEAR_SEC = 1.0
MARGIN = 3.0
STICK = 0.3
COST_L = {
    1: 2.0,
    2: 10.0,
    3: 1000.0,
}  # 셀49-21: L1 300 -> 1000 (사용자 2026-12-23: L1 가중치 더 올림. L1 1칸 = 1 km 더 도는 것과 같음)
NAME = {0: "안전", 1: "L3", 2: "L2", 3: "L1"}
# 셀49-8 (실제 실행 2026-12-22 18:57: 길 6번 바꿨는데 매번 '앞 0 m 에 L2' -> 제자리 회전 16초, 얻은 시간 거의 0)
MIN_AHEAD = 10.0  # 1) 위험 칸이 이만큼 앞일 때만 길을 바꿈. 이미 위험 칸 안(지금 자리 L2·L1)이면 지금 방향으로 계속 달려 벗어남
TURN_MAX = 90.0  # 2) 새 길의 첫 10 m 방향이 지금 차체 방향에서 이만큼 넘게 꺾이면 안 씀 (유턴·제자리 회전 막기)
FIT_SCALE = (
    0.3,
    0.1,
    0.03,
)  # 셀49-21: 위험 비용 그대로는 제한 시간을 넘으면, 위험 비용을 이 비율로 줄여 가며 제한 시간 안에 드는 길 중 가장 덜 위험한 길을 찾음
GAIN = 0.5  # 3) 새 길의 앞 NEAR m 위험 합이 지금 길의 이 비율 이하로 줄 때만 씀


def _length(P):
    return float(np.hypot(*np.diff(P, axis=0).T).sum()) if len(P) > 1 else 0.0


class GunWatch:
    def __init__(self, L, static_w, speed, limit_factor=1.5, far=True):
        self.L, self.speed, self.far = L, speed, far
        self.base_cost = static_w * L.static
        self.limit_factor = limit_factor

    def reset(self, start):
        short = self.L.plan(start)
        self.limit = self.limit_factor * _length(short) / self.speed
        path = self.L.plan(start, self.base_cost)
        self.path = path if _length(path) / self.speed <= self.limit - MARGIN else short
        self.k = 0
        self.last_plan = -99.0
        self.waiting = self.wait_total = self.clear_for = 0.0
        self.n_wait = self.n_replan = 0
        self.why = ""
        self.heading, self.prev = None, tuple(start)
        self.wait_unk, self.unk_done = 0.0, False

    def _track_heading(self, us):
        """지나온 자취(3 m 이상 움직였을 때)로 차체 진행 방향 추정 (도, 북 0 시계방향)"""
        dx, dz = us[0] - self.prev[0], us[1] - self.prev[1]
        if dx * dx + dz * dz >= 9.0:
            self.heading = float(np.degrees(np.arctan2(dx, dz)) % 360)
            self.prev = tuple(us)

    def _risk(self, lv, P):
        """경로 앞 NEAR m 의 위험 합 (L1 300, L2 10, L3 2)"""
        return sum(COST_L.get(int(self.L.R.at(lv, tuple(q))), 0.0) for q in P[: int(NEAR)])

    def _risk_all(self, lv, P):
        """셀49-9: 길 전체 (L1 칸 수, 위험 합)"""
        v = [int(self.L.R.at(lv, tuple(q))) for q in P]
        return sum(1 for x in v if x == 3), sum(COST_L.get(x, 0.0) for x in v)

    def progress(self, us):
        seg = self.path[self.k : self.k + 40]
        if len(seg):
            self.k += int(np.argmin(np.hypot(seg[:, 0] - us[0], seg[:, 1] - us[1])))

    def remain(self):
        return _length(self.path[self.k :]) / self.speed

    def step(self, t, us, lv, dt, fresh=False):
        """-> (길이 바뀌었나, 서서 기다리나, 이유) / fresh = 이번 틱에 적을 새로 봄 (셀49-21: 적을 보면 위험이 있는 한 경로 재탐색)"""
        self.progress(us)
        self._track_heading(us)
        slack = self.limit - t - self.remain()
        tail = f" (제한 시간 여유 {slack:.0f}초)"
        if lv is None and self.far:
            return self._step_unknown(t, us, dt, slack, tail)
        if lv is None:
            self.waiting = 0.0
            self.why = "적이 2초 넘게 가려짐 -> 바라보는 방향 모름, 지금 길 그대로" + tail
            return False, False, self.why
        if self.far:
            return self._step_far(t, us, lv, dt, slack, tail, fresh)
        R = self.L.R
        rest = self.path[self.k : self.k + int(NEAR)]
        lvs = [R.at(lv, tuple(q)) for q in rest]
        bad = max(lvs, default=0)
        here = R.at(lv, tuple(us))
        changed, why_plan = False, ""
        first = next((i for i, v in enumerate(lvs) if v == bad), 0)
        if bad >= 2 and here >= 2:
            why_plan = f"이미 {NAME[here]} 칸 안 -> 길 안 바꾸고 지금 방향으로 계속 달려 벗어남"
        elif bad >= 2 and first < MIN_AHEAD:
            why_plan = f"{NAME[bad]} 가 {first} m 앞 (너무 가까움, {MIN_AHEAD:.0f} m 안) -> 돌면 더 오래 노출, 그대로 지나감"
        elif bad >= 2 and t - self.last_plan >= REPLAN_GAP:
            self.last_plan = t
            near = np.hypot(R.X - us[0], R.Z - us[1]) <= NEAR
            extra = np.zeros_like(self.base_cost)
            for k, c in COST_L.items():
                extra[lv == k] = c
            old = np.zeros(extra.shape, bool)
            for q in self.path[self.k :]:
                old[int(min(max(q[0], 0), 299)), int(min(max(q[1], 0), 299))] = True
            new = self.L.plan(tuple(us), self.base_cost + near * extra + np.where(old, 0.0, STICK))
            same = (
                np.hypot(
                    *(new[min(len(new) - 1, 15)] - self.path[min(len(self.path) - 1, self.k + 15)])
                )
                < 3
            )
            new_t = _length(new) / self.speed
            q = new[min(len(new) - 1, 10)]
            turn = (
                0.0
                if self.heading is None
                else abs(
                    (np.degrees(np.arctan2(q[0] - us[0], q[1] - us[1])) - self.heading + 180) % 360
                    - 180
                )
            )
            r_old, r_new = self._risk(lv, self.path[self.k :]), self._risk(lv, new)
            if same:
                why_plan = f"앞 길 {first} m 에 {NAME[bad]}, 더 나은 길 없음 -> 그대로"
            elif turn > TURN_MAX:
                why_plan = f"앞 길 {first} m 에 {NAME[bad]}, 피하는 길은 {turn:.0f}° 꺾어야 함 (제자리 회전) -> 그대로"
            elif r_new > GAIN * r_old:
                why_plan = f"앞 길 {first} m 에 {NAME[bad]}, 피하는 길도 위험이 비슷 ({r_old:.0f} -> {r_new:.0f}) -> 그대로"
            elif t + new_t > self.limit - MARGIN:
                why_plan = f"앞 길 {first} m 에 {NAME[bad]} 이지만 돌아가면 제한 시간 넘음 ({t + new_t:.0f} > {self.limit:.0f}초) -> 그대로"
            else:
                before = self.remain()
                self.path, self.k, changed = new, 0, True
                self.n_replan += 1
                why_plan = (
                    f"앞 길 {first} m 에 {NAME[bad]} (적이 바라보는 쪽) -> 길 바꿈 (위험 {r_old:.0f} -> {r_new:.0f}, "
                    f"꺾임 {turn:.0f}°, 남은 {before:.0f} -> {new_t:.0f}초)"
                )
                slack = self.limit - t - self.remain()
                tail = f" (제한 시간 여유 {slack:.0f}초)"
        ahead = [R.at(lv, tuple(q)) for q in self.path[self.k : self.k + int(LOOK) + 1]]
        l1_ahead = 3 in ahead
        self.clear_for = 0.0 if l1_ahead else self.clear_for + dt
        wait = False
        if l1_ahead and here != 3 and self.waiting < WAIT_MAX and slack - dt > MARGIN:
            if self.waiting == 0:
                self.n_wait += 1
            self.waiting += dt
            self.wait_total += dt
            wait = True
            why = f"앞 {LOOK:.0f} m 가 적이 바라보는 쪽(L1) -> 지금 자리({NAME[here]})에 서서 기다림 {self.waiting:.0f}/{WAIT_MAX:.0f}초"
        else:
            if self.clear_for >= CLEAR_SEC:
                self.waiting = 0.0
            if here == 3:
                why = "지금 자리가 적이 바라보는 쪽(L1) -> 서지 않고 빨리 벗어남"
            elif l1_ahead:
                why = (
                    "앞이 L1 인데 더 기다리면 제한 시간 부족 -> 그대로 들어감"
                    if slack - dt <= MARGIN
                    else f"{WAIT_MAX:.0f}초 기다려도 앞이 L1 -> 그대로 들어감"
                )
            elif why_plan:
                why = why_plan
            elif bad >= 2:
                why = f"앞 길에 {NAME[bad]} 있지만 더 나은 길 없음 -> 그대로"
            else:
                why = f"앞 {NEAR:.0f} m 길은 적이 바라보는 쪽이 아님 (지금 자리 {NAME[here]}) -> 그대로"
        self.why = why + tail
        return changed, wait, self.why

    # ---------------------------------------------------------------- 셀49-9: 멀리서 보고 L1 피하기
    def _plan_fit(self, t, us, extra, old):
        """셀49-21: 위험 비용 extra 로 길 찾기. 제한 시간을 넘으면 위험 비용을 FIT_SCALE 비율로 줄여 가며 시간 안에 드는 길을 찾음
        -> (길, 걸리는 시간, 쓴 비율) / 끝까지 안 들면 비율 1 의 길"""
        stick = np.where(old, 0.0, STICK)
        first = None
        for sc in (1.0,) + FIT_SCALE:
            new = self.L.plan(tuple(us), self.base_cost + sc * extra + stick)
            new_t = _length(new) / self.speed
            if first is None:
                first = (new, new_t, sc)
            if t + new_t <= self.limit - MARGIN:
                return new, new_t, sc
        return first

    def _step_far(self, t, us, lv, dt, slack, tail, fresh=False):
        R = self.L.R
        rest = self.path[self.k :]
        lvs = [R.at(lv, tuple(q)) for q in rest]
        n1 = sum(1 for v in lvs if v == 3)
        first1 = next((i for i, v in enumerate(lvs) if v == 3), None)
        near2 = 2 in lvs[: int(NEAR)]
        here = R.at(lv, tuple(us))
        changed, why_plan = False, ""
        risky = any(v in (1, 2, 3) for v in lvs)  # 셀49-21: 남은 길에 위험 칸(L3 이상)이 하나라도
        if fresh and risky:
            self.last_plan = -99.0  # 적을 새로 봤으면 바로 재탐색 (1초 간격 무시)
        trig = n1 or near2 or (fresh and risky)
        if trig and here == 3:
            why_plan = "이미 L1 칸 안 -> 길 안 바꾸고 지금 방향으로 빨리 벗어남"
        elif trig and here == 2 and (first1 is None or first1 < MIN_AHEAD):
            why_plan = "이미 L2 칸 안 -> 길 안 바꾸고 지금 방향으로 계속 달려 벗어남"
        elif trig and t - self.last_plan >= REPLAN_GAP:
            self.last_plan = t
            extra = np.zeros_like(self.base_cost)
            for k, c in COST_L.items():
                extra[lv == k] = c
            old = np.zeros(extra.shape, bool)
            for q in rest:
                old[int(min(max(q[0], 0), 299)), int(min(max(q[1], 0), 299))] = True
            new, new_t, sc = self._plan_fit(t, us, extra, old)
            q = new[min(len(new) - 1, 10)]
            turn = (
                0.0
                if self.heading is None
                else abs(
                    (np.degrees(np.arctan2(q[0] - us[0], q[1] - us[1])) - self.heading + 180) % 360
                    - 180
                )
            )
            (o1, r_old), (m1, r_new) = self._risk_all(lv, rest), self._risk_all(lv, new)
            where = (
                f"{first1} m 앞 L1 {n1}칸"
                if n1
                else ("가까운 길에 L2" if near2 else "남은 길에 L2·L3")
            )
            if fresh:
                where = "적 새로 봄 -> 경로 재탐색: " + where
            fit = "" if sc == 1.0 else f", 위험 비용 x{sc:g} 로 줄여 제한 시간 안에 맞춘 길"
            better = m1 < o1 or (m1 == o1 and r_new <= GAIN * r_old)
            if abs(new_t - self.remain()) * self.speed < 2 and m1 == o1:
                why_plan = f"{where}, 더 나은 길 없음"
            elif not better:
                why_plan = (
                    f"{where}, 피하는 길도 L1 {m1}칸 / 위험 {r_old:.0f} -> {r_new:.0f} (덜 줄어듦)"
                )
            elif turn > TURN_MAX and here != 0:
                why_plan = f"{where}, 피하는 길은 {turn:.0f}° 꺾어야 함 (보이는 자리에서 제자리 회전) -> 안 씀"
            elif t + new_t > self.limit - MARGIN:
                why_plan = f"{where}, 위험 비용을 x{FIT_SCALE[-1]:g} 까지 줄여도 돌아가면 제한 시간 넘음 ({t + new_t:.0f} > {self.limit:.0f}초) -> 안 씀"
            else:
                before = self.remain()
                self.path, self.k, changed = new, 0, True
                self.n_replan += 1
                why_plan = (
                    f"{where} (적이 바라보는 쪽, 멀리서 봄) -> 길 바꿈 (L1 {o1} -> {m1}칸, 위험 {r_old:.0f} -> {r_new:.0f}, "
                    f"꺾임 {turn:.0f}°, 남은 {before:.0f} -> {new_t:.0f}초{fit})"
                )
                slack = self.limit - t - self.remain()
                tail = f" (제한 시간 여유 {slack:.0f}초)"
                rest = self.path
                lvs = [R.at(lv, tuple(q)) for q in rest]
                first1 = next((i for i, v in enumerate(lvs) if v == 3), None)
        # 서서 기다릴지
        stop, why_stop = False, ""
        if first1 is not None and first1 <= SAFE_LOOK:
            cover_ahead = any(v == 0 for v in lvs[1:first1])
            if here == 0 and not cover_ahead:
                stop, why_stop = (
                    True,
                    f"앞 {first1} m 가 L1, 여기가 그 앞 마지막 엄폐 칸(적 시선·사거리 밖) -> 숨어서 적이 돌아설 때까지 기다림",
                )
            elif here == 1 and first1 <= LOOK:
                stop, why_stop = (
                    True,
                    f"앞 {first1} m 가 L1, 엄폐 칸 없음 -> 지금 자리(L3)에 서서 기다림",
                )
        self.clear_for = 0.0 if (first1 is not None and first1 <= LOOK) else self.clear_for + dt
        wait = False
        if stop and self.waiting < WAIT_MAX and slack - dt > MARGIN:
            if self.waiting == 0:
                self.n_wait += 1
            self.waiting += dt
            self.wait_total += dt
            wait = True
            why = f"{why_stop} {self.waiting:.0f}/{WAIT_MAX:.0f}초"
        else:
            if not stop and self.clear_for >= CLEAR_SEC:
                self.waiting = 0.0
            if here == 3:
                why = "지금 자리가 적이 바라보는 쪽(L1) -> 서지 않고 빨리 벗어남"
            elif stop:
                why = (
                    "앞이 L1 인데 더 기다리면 제한 시간 부족 -> 그대로 들어감"
                    if slack - dt <= MARGIN
                    else f"{WAIT_MAX:.0f}초 기다려도 앞이 L1 -> 그대로 들어감"
                )
            elif why_plan:
                why = why_plan + (
                    " -> 그대로" if not changed and "->" not in why_plan.split(",")[-1] else ""
                )
            elif first1 is not None:
                why = f"남은 길 {first1} m 앞에 L1 (아직 멀음, {SAFE_LOOK:.0f} m 안에 오면 엄폐 칸에서 기다림) -> 그대로"
            else:
                why = f"남은 길 전체에 적이 바라보는 쪽(L1) 없음 (지금 자리 {NAME[here]}) -> 그대로"
        self.why = why + tail
        return changed, wait, self.why

    def _step_unknown(self, t, us, dt, slack, tail):
        """셀49-9: 적 방향 모름 (아직 못 봄 / 2초 넘게 가려짐) -> 엄격하게.
        길은 고정 노출을 피하는 길(base_cost) 그대로. 앞 길이 곧 노출 칸에 들어가고 지금 자리가 엄폐 칸이면
        여기서 적이 보일 때까지 WAIT_UNK 초 기다림 (엄폐 칸에서도 사거리 밖으로는 보일 수 있음 -> 보이면 방향을 보고 판단)"""
        self.waiting = 0.0
        S = self.L.static
        ex = lambda q: S[int(min(max(q[0], 0), 299)), int(min(max(q[1], 0), 299))] > EXPO
        rest = self.path[self.k : self.k + int(SAFE_LOOK)]
        firstE = next((i for i, q in enumerate(rest) if ex(q)), None)
        hereE = ex(us)
        if hereE:
            self.unk_done = False
            self.wait_unk = 0.0
        if firstE is not None and not hereE and firstE <= 4 and not self.unk_done:
            if self.wait_unk < WAIT_UNK and slack - dt > MARGIN:
                if self.wait_unk == 0:
                    self.n_wait += 1
                self.wait_unk += dt
                self.wait_total += dt
                self.why = (
                    f"적 방향 모름 + {firstE} m 앞부터 적 영역에서 보이는 노출 구간 -> 마지막 엄폐 칸에서 적이 보일 때까지 기다림 "
                    f"{self.wait_unk:.0f}/{WAIT_UNK:.0f}초" + tail
                )
                return False, True, self.why
            self.unk_done = True
        if hereE:
            why = "적 방향 모름, 지금 노출 칸 -> 빨리 지나감 (고정 노출 피하는 길)"
        elif self.unk_done and firstE is not None:
            why = f"적 방향 모름, {WAIT_UNK:.0f}초 기다려도 적이 안 보임 (또는 시간 부족) -> 노출 구간 들어감"
        else:
            why = "적 방향 모름 -> 고정 노출(적 영역 어디서든 보이고 닿는 칸)을 피하는 길 그대로"
        self.why = why + tail
        return False, False, self.why
