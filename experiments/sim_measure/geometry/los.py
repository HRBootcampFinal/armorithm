# ============================================================
# los.py : 가시선(Line of Sight) 계산 module
#  - 장애물 = 위에서 본 네모 상자 (x_min, x_max, z_min, z_max)  ← /update_obstacle 형식 그대로
#  - 두 점을 잇는 선분이 어떤 상자를 지나가면 "가려짐"
#  - 높이는 고려하지 않음 (3단계 실험에서 집이 7° 포탄을 막는 것 확인)
#  - 다른 팀원도 import 해서 사용:  from los import line_of_sight
# ============================================================
import math


def segment_box_entry(p0, p1, box, margin=0.0):
    """
    선분 p0→p1이 상자 box에 처음 들어가는 위치를 0~1 비율(t)로 반환. 안 지나가면 None.
    p0, p1: {"x":..., "z":...}
    box: {"x_min", "x_max", "z_min", "z_max"}
    margin: 상자를 사방으로 이만큼 키워서 계산 (전차 크기 여유 등)
    방법: slab method - x 범위와 z 범위 각각에서 선분이 안에 있는 구간을 구해 겹치는지 봄
    """
    t_enter, t_exit = 0.0, 1.0
    for axis in ("x", "z"):
        a0, a1 = p0[axis], p1[axis]
        lo, hi = box[f"{axis}_min"] - margin, box[f"{axis}_max"] + margin
        d = a1 - a0
        if abs(d) < 1e-9:  # 이 축으로는 안 움직임 → 범위 밖이면 절대 안 만남
            if a0 < lo or a0 > hi:
                return None
            continue
        t1, t2 = (lo - a0) / d, (hi - a0) / d
        if t1 > t2:
            t1, t2 = t2, t1
        t_enter, t_exit = max(t_enter, t1), min(t_exit, t2)
        if t_enter > t_exit:  # 두 축의 구간이 안 겹침 → 안 지나감
            return None
    return t_enter


def line_of_sight(a, b, obstacles, margin=0.0, ignore_inside=True):
    """
    a에서 b가 보이는지 판단
    반환: (보이는지 True/False, 가로막은 장애물 번호 또는 None, a에서 가로막힌 지점까지 거리 또는 None)
    ignore_inside: a나 b가 상자 안(또는 바로 옆)에 있으면 그 상자는 무시 (엄폐물에 붙어 있는 경우)
    """
    total = math.hypot(b["x"] - a["x"], b["z"] - a["z"])
    best_t, best_i = None, None
    for i, box in enumerate(obstacles):
        if ignore_inside and (point_in_box(a, box, margin) or point_in_box(b, box, margin)):
            continue
        t = segment_box_entry(a, b, box, margin)
        if t is not None and (best_t is None or t < best_t):
            best_t, best_i = t, i
    if best_t is None:
        return True, None, None
    return False, best_i, best_t * total


def point_in_box(p, box, margin=0.0):
    """점 p가 상자 안에 있는지"""
    return (
        box["x_min"] - margin <= p["x"] <= box["x_max"] + margin
        and box["z_min"] - margin <= p["z"] <= box["z_max"] + margin
    )


if __name__ == "__main__":
    # 간단한 자체 테스트
    house = {"x_min": 0, "x_max": 10, "z_min": 0, "z_max": 10}
    print(
        line_of_sight({"x": -10, "z": 5}, {"x": 20, "z": 5}, [house])
    )  # 가로지름 → (False, 0, 10.0)
    print(
        line_of_sight({"x": -10, "z": 20}, {"x": 20, "z": 20}, [house])
    )  # 위로 지나감 → (True, None, None)
