# ============================================================
# 셀44-15: tank_autonomy/decide/planning/m4/aim.py  (불리 판정: 누가 먼저 겨누나)
#  - M3 와 같은 정의: 적이 우리를 겨누는 시간(T적) < 우리가 적을 겨누는 시간(T우리) 이면 불리
#      T = max(좌우로 돌 각 / 40, 위로 들 각 / 6, 아래로 내릴 각 / 3.5)   (셀37 실측: 우리 포탑도 같은 속도)
#      경사 때문에 포신이 거기까지 안 가면 T = 무한대 (못 겨눔)
#  - 적 포신(좌우·위아래)은 발견한 순간 인식 결과(Observation)로 받은 값, 우리 포신은 /get_action 의 turret
# ============================================================
import math

YAW_RATE, UP_RATE, DOWN_RATE = 40.0, 6.0, 3.5
REACH_SLACK = 0.5  # 경사 계산 오차 (°)
TIE = 0.3  # 셀44-21: 우리가 이만큼 넘게 빠르지 않으면 (비슷하면) 불리로 봄 (초)


def bearing(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


def aim_time(T, shooter, yaw, pitch, target):
    """T = 지형. shooter 자리에서 포신이 (yaw, pitch) 일 때 target 을 겨누기까지 (초)"""
    az = bearing(shooter, target)
    need = T.need_pitch(shooter, target)
    lo, hi = T.pitch_limits(shooter[0], shooter[1], az)
    if not lo - REACH_SLACK <= need <= hi + REACH_SLACK:
        return math.inf
    up = need - pitch
    return max(
        abs((az - yaw + 180) % 360 - 180) / YAW_RATE, up / UP_RATE if up > 0 else -up / DOWN_RATE
    )


def said(j):
    """판정에 쓴 적의 시간을 글로"""

    def sec(v):
        return "못 겨눔" if math.isinf(v) else f"{v:.1f}초"

    best = j.get("t_best", j["t_enemy"])
    return sec(j["t_enemy"]) + (
        f" (덜컹임이 가라앉으면 {sec(best)})" if j["t_enemy"] - best > 0.15 else ""
    )


def judge(T, us, our_gun, enemy, enemy_gun):
    """
    -> dict(t_enemy, t_ours, t_best, unfavorable). gun = (좌우, 위아래)
    셀44-21: 달리는 전차는 덜컹이며 포신 위아래가 한 틱에 5 ~ 7° 씩 튐 (실제 A3·A4: 그 때문에 '불리하지 않음' 이 나와 1.8초 늦게 피함)
      -> 적의 위아래는 곧 맞을 수 있다고 보고 좌우만으로 잰 시간(t_best)을 씀. 경사 때문에 아예 못 겨누면 그대로 무한대
    """
    te, tu = aim_time(T, enemy, *enemy_gun, us), aim_time(T, us, *our_gun, enemy)
    best = (
        te
        if math.isinf(te)
        else abs((bearing(enemy, us) - enemy_gun[0] + 180) % 360 - 180) / YAW_RATE
    )
    return {"t_enemy": te, "t_ours": tu, "t_best": best, "unfavorable": best < tu + TIE}
