"""적 서버의 실제 값 -> Observation. 시험·평가 전용 (관찰자 원칙: tank_autonomy 에서 쓰지 않음)"""

from tank_autonomy.decide.planning.m4.perception import Observation


def from_enemy_state(e):
    """적 서버 /state -> Observation (포신 값이 없으면 None)"""
    try:
        return Observation(
            float(e["x"]),
            float(e["z"]),
            float(e["turret_yaw"]) % 360,
            float(e["turret_pitch"]),
            None if e.get("body_yaw") is None else float(e["body_yaw"]) % 360,
        )
    except (KeyError, TypeError, ValueError):
        return None
