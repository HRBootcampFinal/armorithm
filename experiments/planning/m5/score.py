# ============================================================
# 셀49-14: experiments/planning/m5/score.py  (M5 원거리 판 점수)
#  - 사용자 (2026-12-23): "판 점수 넣어줘" (L1 을 지나가면 음의 보상)
#  - 도착: 제한 시간 안 +100, 늦으면 넘은 1초마다 -2 (100 에서 깎음, 0 아래로는 안 감), 도착 못 하면 0
#  - 실제 L1 1초마다 -20 : 실제 포신이 우리 방향 ±TRUE_L1_DEG 안 + 서로 보임 + 사거리 안 (판단에는 안 쓰고 채점에만)
#  - 팀 지도 L1급(위험도 >= 0.6) 칸에 있던 1초마다 -5 : 위험하다고 알면서 들어간 시간
#  - 팀 지도 L2급 1초마다 -1, L3급 0
#  - 끼임(뒤로 빠짐) 1번마다 -5
#  - 시간은 출발부터 도착까지만 셈 (도착 뒤 서 있는 시간은 안 셈)
# ============================================================
ARRIVE = 100.0
LATE_PER_S = 2.0
TRUE_L1_PER_S = 20.0
TEAM_L1_PER_S = 5.0
TEAM_L2_PER_S = 1.0
STUCK_EACH = 5.0
TRUE_L1_DEG = 10.0


class Score:
    def __init__(self, limit):
        self.limit = limit
        self.reset()

    def reset(self):
        self.true_l1 = self.team_l1 = self.team_l2 = 0.0
        self.stuck = 0
        self.arrived_t = None
        self.done = False

    def tick(self, dt, team_level, true_l1):
        if self.done:
            return
        dt = min(max(dt, 0.0), 1.5)  # 틱이 크게 비면 (시뮬레이터 멈춤 등) 1.5초까지만
        if true_l1:
            self.true_l1 += dt
        if team_level == 3:
            self.team_l1 += dt
        elif team_level == 2:
            self.team_l2 += dt

    def arrive(self, t):
        if not self.done:
            self.arrived_t, self.done = t, True

    def parts(self):
        if self.arrived_t is None:
            a = 0.0
        elif self.arrived_t <= self.limit:
            a = ARRIVE
        else:
            a = max(0.0, ARRIVE - LATE_PER_S * (self.arrived_t - self.limit))
        return {
            "도착": a,
            "실제 L1": -TRUE_L1_PER_S * self.true_l1,
            "팀 L1급": -TEAM_L1_PER_S * self.team_l1,
            "팀 L2급": -TEAM_L2_PER_S * self.team_l2,
            "끼임": -STUCK_EACH * self.stuck,
        }

    def total(self):
        return sum(self.parts().values())

    def line(self):
        p = self.parts()
        arr = (
            "도착 못 함"
            if self.arrived_t is None
            else f"{self.arrived_t:.1f}초 도착 (제한 {self.limit:.0f}초{', 늦음' if self.arrived_t > self.limit else ''})"
        )
        return (
            f"[판 점수] {self.total():.1f}점 = 도착 {p['도착']:+.0f} ({arr}) / 실제 L1 {self.true_l1:.1f}초 {p['실제 L1']:+.1f}"
            f" / 팀 L1급 {self.team_l1:.1f}초 {p['팀 L1급']:+.1f} / 팀 L2급 {self.team_l2:.1f}초 {p['팀 L2급']:+.1f}"
            f" / 끼임 {self.stuck}번 {p['끼임']:+.0f}"
        )
