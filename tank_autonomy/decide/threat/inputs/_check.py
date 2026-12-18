"""형식 검사 도우미."""
import math


def num(v) -> bool:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def vec3(v) -> bool:
    return isinstance(v, dict) and all(num(v.get(k)) for k in ("x", "y", "z"))


def vec2(v) -> bool:
    return isinstance(v, dict) and all(num(v.get(k)) for k in ("x", "z"))


def opt_num(v) -> bool:
    return v is None or num(v)
