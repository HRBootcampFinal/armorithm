# ============================================================
# 셀48-5: tank_autonomy/decide/planning/m5/cautious.py  (M5-4 1차: 조심해서 가기 = 구간별 속도 + 관측 정지 + 적 포신 보고 기다리기)
#  - 사용자 요청 (2026-12-22): '사주경계를 하며 조심조심 최종 목적지까지'. 길은 아직 순수 최단경로 그대로 (길 바꾸기는 다음 단계)
#  - 위험 구간 (고정, tank_autonomy/decide/planning/m5/threat): 적이 영역 어딘가에서 보고 맞힐 수 있는 칸 (비율 > ENTER)
#      관측 자리 = 위험 구간에 들어가기 바로 전, 아무 적 자리에서도 못 맞히는데 적 영역이 보이는 자리 (사거리보다 멀리서 봄)
#  - 단계
#      approach : 위험 구간 밖. 빠르게 (SPEED_SAFE)
#      observe  : 관측 자리에 서서 적을 찾음. 포신을 OBS_SEEN 초 보면, 못 보면 OBS_MAX 초 뒤 들어감
#      advance  : 위험 구간 안. 천천히 (SPEED_BAND). 틱마다 위험 지도(tank_autonomy/decide/planning/m5/risk, 본 것으로만)로
#                   지금 자리가 L1 -> 멈추지 않고 계속 감 (서 있으면 더 위험)
#                   앞 LOOK m 안에 L1 칸 -> 지금 자리가 L1 이 아니면 서서 기다림 (WAIT_MAX 초 넘으면 천천히 들어감)
#                   그 밖 -> 감
#      leave    : 위험 구간을 지남. 다시 빠르게
#  - 모든 판단은 reason 문자열로 남김 (판단 이유 출력 필수, 사용자 결정)
# ============================================================
import math

import numpy as np

from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m5 import baseline as bl
from tank_autonomy.decide.planning.m5 import threat

SPEED_SAFE = 0.6  # 위험 구간 밖 세기 (11.6 m/s)
SPEED_BAND = 0.3  # 위험 구간 안 세기 (5.8 m/s)
ENTER = 0.05  # 적 자리 5% 넘게 맞힐 수 있는 칸 = 위험 구간 (0 이면 길 141 m 가 들어가는데 앞쪽 70 m 는 1 ~ 3% 라 거의 안전)
OBS_BACK = 3.0  # 위험 구간 시작에서 이만큼 앞 (m) 까지가 관측 자리 후보
OBS_RANGE = 40.0  # 위험 구간 시작 OBS_RANGE m 앞부터 (그 안에서 적 영역이 가장 많이 보이는 자리)
OBS_SEEN = 2.0  # 적 포신을 이만큼 보면 관측 끝 (초)
OBS_MAX = 8.0  # 못 봐도 이만큼 지나면 들어감 (초)
LOOK = 15.0  # 이만큼 앞 길에 L1 칸이 있나 (m)
WAIT_MAX = 8.0  # 한 번에 기다리는 최대 (초)
RESUME_GAP = 2.0  # 기다림을 끝내고 다시 설 때까지 최소 (초): 서고 가기를 틱마다 바꾸지 않게
STOP = ("STOP", 1.0, "", 0.0)


class Cautious:
    def __init__(self, B=None):
        self.B = B if B is not None else bl.boxes()
        self.hit, self.see = threat.load()
        base = bl.make_route(self.B, speed_cap=SPEED_SAFE)
        f = threat.along(base.pts, self.hit)
        self.band = f > ENTER
        v = np.where(self.band, np.minimum(base.v, d.V_MAX * SPEED_BAND), base.v)
        self.route = d.Route(base.pts, base.s, self._smooth_v(base.s, v))
        idx = np.where(self.band)[0]
        self.s_in = float(base.s[idx[0]]) if len(idx) else math.inf
        self.s_out = float(base.s[idx[-1]]) if len(idx) else math.inf
        see = threat.along(base.pts, self.see)
        cand = [
            i
            for i in range(len(base.s))
            if self.s_in - OBS_RANGE <= base.s[i] <= self.s_in - OBS_BACK and not self.band[i]
        ]
        k = max(cand, key=lambda i: (round(see[i], 2), i)) if cand else 0
        self.obs_i, self.obs_s = k, float(base.s[k])
        self.obs_see = float(see[k])
        self.reset()

    @staticmethod
    def _smooth_v(s, v):
        """속도가 갑자기 줄지 않게 앞에서 미리 줄임 (tank_autonomy/decide/planning/m4/drive._speeds 와 같은 감속)"""
        w = v**2 + 2 * d.DECEL * s
        return np.sqrt(np.minimum.accumulate(w[::-1])[::-1] - 2 * d.DECEL * s)

    def reset(self):
        self.f = d.Follower(self.route, self.B, finish=bl.finish_area())
        self.state, self.t_state, self.seen_sec = "approach", None, 0.0
        self.wait_t0, self.resume_t, self.reason = None, -99.0, ""
        self.waits, self.wait_total = 0, 0.0

    def where(self):
        return float(self.route.s[self.f.i])

    def _go(self, new, now, why):
        self.state, self.t_state = new, now
        return why

    def step(self, now, pos, heading, speed, lv=None, level_at=None, seen=False, dt_tick=0.6):
        """한 틱 -> (명령, 판단 이유). lv: 지금 위험 지도 [ix, iz] (없으면 None), level_at(p): 칸 단계"""
        cmd = self.f.step(pos, heading, speed)
        s = self.where()
        why = self.reason
        if self.t_state is None:
            self.t_state = now
        if self.state == "approach":
            if self.s_in < math.inf and s >= self.obs_s - 1.0:
                why = self._go(
                    "observe",
                    now,
                    f"관측 자리 도착 (위험 구간 {self.s_in - s:.0f} m 앞, 적 영역 {self.obs_see * 100:.0f}% 보임) -> 서서 적 포신 찾기",
                )
                self.seen_sec = 0.0
            else:
                why = f"위험 구간 밖 -> 빠르게 (위험 구간까지 {self.s_in - s:.0f} m)"
        if self.state == "observe":
            self.seen_sec += dt_tick if seen else 0.0
            waited = now - self.t_state
            if self.seen_sec >= OBS_SEEN:
                why = self._go(
                    "advance", now, f"적 포신 {self.seen_sec:.1f}초 관측함 -> 위험 구간 들어감"
                )
            elif waited >= OBS_MAX:
                why = self._go(
                    "advance",
                    now,
                    f"{waited:.0f}초 동안 적을 {'못 봄' if self.seen_sec == 0 else f'{self.seen_sec:.1f}초만 봄'} -> 천천히 들어감",
                )
            else:
                self.reason = f"관측 중 ({waited:.1f}초, 적 {'보임' if seen else '안 보임'})"
                self.f.last = STOP
                return STOP, self.reason
        if self.state == "advance" and s > self.s_out:
            why = self._go("leave", now, "위험 구간 지남 -> 다시 빠르게")
        if self.state == "advance" and lv is not None:
            here = level_at(pos)
            ahead = self._ahead_level(s, level_at)
            if here == 3:
                self.wait_t0 = None
                why = "지금 자리가 L1 -> 서지 않고 계속 감 (서 있으면 더 위험)"
            elif ahead == 3 and (self.wait_t0 is not None or now - self.resume_t > RESUME_GAP):
                self.wait_t0 = self.wait_t0 or now
                waited = now - self.wait_t0
                if waited < WAIT_MAX:
                    if waited == 0:
                        self.waits += 1
                    self.wait_total += dt_tick
                    self.reason = f"앞 {LOOK:.0f} m 안에 L1 칸, 지금 자리는 {['안전', 'L3', 'L2'][here]} -> 서서 기다림 ({waited:.1f}초, 적 {'보임' if seen else '안 보임'})"
                    self.f.last = STOP
                    return STOP, self.reason
                why = f"{WAIT_MAX:.0f}초 기다려도 앞이 L1 -> 천천히 들어감"
                self.wait_t0, self.resume_t = None, now
            else:
                if self.wait_t0 is not None:
                    why = "앞에 L1 칸 없어짐 -> 다시 감"
                    self.resume_t = now
                else:
                    why = f"위험 구간 안 ({['안전', 'L3', 'L2', 'L1'][here]}) -> 천천히"
                self.wait_t0 = None
        self.reason = why
        return cmd, why

    def _ahead_level(self, s, level_at):
        pts, S = self.route.pts, self.route.s
        j0 = self.f.i
        j1 = int(np.searchsorted(S, s + LOOK))
        return max((level_at(pts[j]) for j in range(j0, min(j1 + 1, len(pts)), 2)), default=0)
