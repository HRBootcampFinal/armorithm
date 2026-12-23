"""갱신 멈춤(Q_FROZEN) 감지. 값이 있어도 갱신이 멈췄으면 정상으로 쓰지 않는다.

규칙과 근거 (config input.freeze, 실측: verification/v6_measure, v3, v5 로그)
  F1  /info playerPos가 info_pos_repeat_n번 연속 비트 단위로 같으면 FROZEN (기본 2 = 직전 프레임과 같으면 즉시).
      근거: simulation 실측 995프레임(3개 실행)에서 연속 두 프레임 위치가 같은 경우 0회 (정지 중에도 물리 떨림).
  F2  /get_action position·turret(0.01 반올림)가 action_identical_max_s 넘게 같으면 FROZEN.
      근거: 정지 중 같은 값 연속 최대 6회·3.004 s (12개 실행 약 2,300건) → 3.5 s. 이 시간 안에서는 정지와 멈춤을 구분할 수 없다
      → 남은 위험을 시간으로 제한한다 (unchanged_s를 함께 보고).
  F1b simulation: /info 위치가 cross_info_n 프레임 넘게 그대로인데 같은 기간 /get_action 위치가 pos_tol_m 넘게 움직였으면 FROZEN.
  F3  simulation: /info 포탑 값이 cross_info_n 프레임 넘게 그대로인데 같은 기간 /get_action turret가 turret_tol_deg 넘게
      움직였으면 /info 포탑 FROZEN (두 출처 교차 확인).
  F1이나 F1b로 /info 위치가 멈췄으면 같은 /info 흐름에서 온 다른 값(속도·차체·포탑)도 FROZEN으로 본다.
  F5  우리가 보낸 명령과 값 변화가 맞지 않으면 FROZEN (receiver._command_mismatch).
      선회(Q·E) 명령을 보냈는데 다음 /get_action 포탑 방위가 그대로, 또는 이동(W·S)을 1 s 넘게 보냈는데 위치가 그대로.
      F2의 시간 창(정지와 멈춤을 구분할 수 없는 구간) 안에서도 움직이고 있어야 할 때의 멈춤은 바로 잡는다.
  F4  인식 트랙이 OBSERVED인데 t_gen이 늘어나는 동안 t_last_obs가 track_obs_repeat_n번 그대로면 FROZEN (receiver._on_tracks).
"""
from __future__ import annotations

from typing import Optional


class ExactRepeat:
    """F1: 같은 값이 n번 연속이면 멈춤."""

    def __init__(self, n: int):
        self.n = n
        self.last = None
        self.count = 0

    def update(self, value) -> bool:
        self.count = self.count + 1 if value == self.last else 1
        self.last = value
        return self.count >= self.n

    def reset(self):
        self.last, self.count = None, 0


class IdenticalSpan:
    """F2: 같은 값이 max_s 넘게 이어지면 멈춤. 반환 (frozen, unchanged_s)."""

    def __init__(self, max_s: float):
        self.max_s = max_s
        self.last = None
        self.since: Optional[float] = None

    def update(self, value, t_recv: float) -> tuple[bool, float]:
        if value != self.last or self.since is None:
            self.last, self.since = value, t_recv
        span = t_recv - self.since
        return span > self.max_s, span

    def reset(self):
        self.last, self.since = None, None


class CrossSource:
    """F1b·F3: /info 값은 그대로인데 같은 기간 /get_action 값은 tol 넘게 움직였는지 (두 출처 교차 확인).

    /get_action은 /info보다 최대 약 0.5 s 늦게 온다. /info가 두 프레임 그대로일 때의 /get_action 값을 기준으로 삼아,
    움직임이 멈추는 순간의 시차 때문에 생기는 오탐을 막는다. angular=True면 첫 성분을 방위(360° 순환)로 본다.
    """

    def __init__(self, n_info: int, tol: float, angular: bool = False):
        self.n_info, self.tol, self.angular = n_info, tol, angular
        self.info_val = None
        self.info_same = 0
        self.action_ref = None
        self.action_now = None

    def on_action(self, value: tuple):
        self.action_now = value

    def _dist(self, a, b) -> float:
        if self.angular:
            return max(abs((a[0] - b[0] + 180.0) % 360.0 - 180.0), *(abs(x - y) for x, y in zip(a[1:], b[1:])))
        return max(abs(x - y) for x, y in zip(a, b))

    def on_info(self, value: tuple) -> bool:
        if value != self.info_val:
            self.info_val, self.info_same, self.action_ref = value, 1, None
            return False
        self.info_same += 1
        if self.info_same == 2:
            self.action_ref = self.action_now
        if self.info_same <= self.n_info or self.action_ref is None or self.action_now is None:
            return False
        return self._dist(self.action_now, self.action_ref) > self.tol

    def reset(self):
        self.__init__(self.n_info, self.tol, self.angular)
