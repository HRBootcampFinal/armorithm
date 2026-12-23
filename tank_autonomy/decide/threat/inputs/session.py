"""세션(에피소드)·순서 규칙. v3.1 5.3 R1~R5 (verification/v3_sim_check/scripts/session_rules.py)를 옮기고 R1'·R6을 더했다.

  R1  /init 수신 → 다음 /info에서 새 에피소드.
  R1' [제안] /init 뒤 첫 /info가 이전 시간축의 연장(t ≥ reset_time_max_s 이고 t ≤ 이전 마지막 시각 + max_sim_ahead_s)이면
      재시작 전에 보낸 메시지가 늦게 온 것으로 보고 버린다 (Q_CROSS_EPISODE). 이런 메시지가 reset_confirm_n개 연속이면
      시각이 초기화되지 않은 재시작으로 보고 새 에피소드를 연다 (reason=init_without_time_reset).
  R2  time > 마지막 수용 time → 수용.
  R3  time == 마지막 수용 time → 중복 폐기.
  R4  time < 마지막 수용 time → 역행 폐기. 후보 reset_confirm_n개가 연속·증가하고 첫 후보 < reset_time_max_s이면
      /init 없는 재시작으로 보고 새 에피소드 (reason=time_reset_without_init).
  R5  수신기 시작 뒤 /init 없이 처음 받은 /info → 새 에피소드 (reason=receiver_start).
  R6  [제안] 수용 후보의 sim_time 진행이 수신 시각 진행보다 max_sim_ahead_s 넘게 앞서고, 그 time이 이전 에피소드의
      시간축 안(≤ 이전 마지막 시각 + max_sim_ahead_s)이면 이전 에피소드의 늦은 메시지로 보고 버린다 (Q_CROSS_EPISODE).
      재시작 직후 옛 시간축(큰 time) 메시지가 R2로 잘못 수용되는 것을 막는다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

ACCEPT, DUPLICATE, OUT_OF_ORDER, CROSS_EPISODE = "ACCEPT", "DUPLICATE", "OUT_OF_ORDER", "CROSS_EPISODE"


@dataclass
class Decision:
    time: float
    t_recv: float
    action: str
    episode: int
    new_episode_reason: Optional[str] = None


@dataclass
class SessionTracker:
    reset_confirm_n: int = 3
    reset_time_max_s: float = 2.0
    max_sim_ahead_s: float = 2.0
    episode: int = 0
    last_time: Optional[float] = None
    prev_last_time: Optional[float] = None
    init_pending: bool = False
    ep_anchor: Optional[tuple] = None                 # (t0, recv0) 에피소드 기준점
    candidates: list = field(default_factory=list)    # R4 후보 [(t, recv)]
    stragglers: int = 0                               # R1' 연속 수

    @classmethod
    def from_config(cls, cfg: dict) -> "SessionTracker":
        s = cfg["session"]
        return cls(int(s["reset_confirm_n"]), float(s["reset_time_max_s"]), float(s["max_sim_ahead_s"]))

    def on_init(self) -> None:
        self.init_pending = True
        self.stragglers = 0

    def _new(self, t, recv, reason) -> Decision:
        self.episode += 1
        self.prev_last_time = self.last_time
        self.last_time = t
        self.ep_anchor = (t, recv)
        self.candidates = []
        self.init_pending = False
        self.stragglers = 0
        return Decision(t, recv, ACCEPT, self.episode, reason)

    def on_info(self, t: float, t_recv: float) -> Decision:
        if self.init_pending:                                                     # R1 / R1'
            old = self.last_time
            if (old is not None and t >= self.reset_time_max_s and t <= old + self.max_sim_ahead_s):
                self.stragglers += 1
                if self.stragglers >= self.reset_confirm_n:
                    return self._new(t, t_recv, "init_without_time_reset")
                return Decision(t, t_recv, CROSS_EPISODE, self.episode)
            return self._new(t, t_recv, "init")
        if self.last_time is None:                                                # R5
            return self._new(t, t_recv, "receiver_start")
        if t > self.last_time:                                                    # R2 + R6
            t0, r0 = self.ep_anchor
            ahead = (t - t0) - (t_recv - r0)
            # 옛 시간축과 맞는 메시지만 의심한다 (지연 도착한 기준점 때문에 생기는 오탐을 줄임)
            if (ahead > self.max_sim_ahead_s and self.prev_last_time is not None
                    and t <= self.prev_last_time + self.max_sim_ahead_s):
                return Decision(t, t_recv, CROSS_EPISODE, self.episode)
            self.candidates = []
            self.last_time = t
            return Decision(t, t_recv, ACCEPT, self.episode)
        if t == self.last_time:                                                   # R3
            return Decision(t, t_recv, DUPLICATE, self.episode)
        if self.candidates and t <= self.candidates[-1][0]:                       # R4
            self.candidates = []
        self.candidates.append((t, t_recv))
        if len(self.candidates) >= self.reset_confirm_n and self.candidates[0][0] < self.reset_time_max_s:
            return self._new(t, t_recv, "time_reset_without_init")
        return Decision(t, t_recv, OUT_OF_ORDER, self.episode)
