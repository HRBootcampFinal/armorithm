# ============================================================
# 셀26: tank_autonomy/decide/planning/m3/los.py  (M3-1 시야 계산: 적이 볼 수 있는 칸 지도)
#  - 왜 필요한가
#      1) M3의 모든 판단의 바탕: '적이 우리를 볼 수 있는 칸'을 알아야
#         노출 비용(M3-2)과 안전 진지(M3-3)를 고를 수 있음
#      2) 기준 = 사거리 안 + 적에서 그 칸까지 직선이 장애물에 안 막힘 (LOS, Line Of Sight)
#         -> 장애물은 '부풀리지 않은 원래 크기'로 씀 (부풀림은 우리 전차 충돌용이라 시야와 무관)
#      3) can_see(a, b)는 셀25 EnemySource의 noisy 모드에 넣어서 '가려지면 못 봄'으로 씀
#      4) 포신 방향 부채꼴(facing, half_fov)은 지금은 안 씀 -> M4/M5에서 켬 (자리만 만들어 둠)
#  - 칸 좌표: vis[ix, iz], 칸 중심 = (ix + 0.5, iz + 0.5)
#  - 단독 실행(자체 점검): python -m tank_autonomy.decide.planning.m3.los
# ============================================================
import math
import time

import numpy as np

MAP_SIZE = 300
ENEMY_RANGE = 150.0  # 적 사거리 (시나리오 150m 기준, 나중에 팀과 확정)


def _box(o):
    """장애물 1개 -> (x_min, x_max, z_min, z_max)  (객체/딕셔너리 둘 다 받음)"""
    if isinstance(o, dict):
        return float(o["x_min"]), float(o["x_max"]), float(o["z_min"]), float(o["z_max"])
    return float(o.x_min), float(o.x_max), float(o.z_min), float(o.z_max)


def _blocked(ex, ez, px, pz, boxes):
    """
    적 (ex, ez)에서 여러 점 (px, pz)까지 직선이 장애물 상자에 막히는지 한 번에 계산 (numpy)
      - slab 방식: 직선을 t(0=적, 1=목표점)로 표현하고, x 범위·z 범위에 들어가는 t 구간이 겹치면 막힘
    """
    dx = px - ex
    dz = pz - ez
    hit = np.zeros(px.shape, dtype=bool)
    with np.errstate(divide="ignore", invalid="ignore"):
        for x0, x1, z0, z1 in boxes:
            in_x = x0 <= ex <= x1  # 직선이 x방향으로 안 움직일 때: 적이 x 범위 안이면 항상 통과
            in_z = z0 <= ez <= z1
            tx0, tx1 = (x0 - ex) / dx, (x1 - ex) / dx
            tz0, tz1 = (z0 - ez) / dz, (z1 - ez) / dz
            txn = np.where(dx == 0, -np.inf if in_x else np.inf, np.minimum(tx0, tx1))
            txf = np.where(dx == 0, np.inf if in_x else -np.inf, np.maximum(tx0, tx1))
            tzn = np.where(dz == 0, -np.inf if in_z else np.inf, np.minimum(tz0, tz1))
            tzf = np.where(dz == 0, np.inf if in_z else -np.inf, np.maximum(tz0, tz1))
            t_in = np.maximum(txn, tzn)  # 상자에 들어가는 t
            t_out = np.minimum(txf, tzf)  # 상자에서 나오는 t
            hit |= (t_in <= t_out) & (t_out >= 0) & (t_in <= 1)
    return hit


def _bearing(fx, fz, tx, tz):
    """(fx,fz)에서 (tx,tz)를 보는 방향 (0° = +z, 시계방향) - 우리 코드와 같은 기준"""
    return np.degrees(np.arctan2(tx - fx, tz - fz)) % 360


def visibility_map(enemy, obstacles, rng=ENEMY_RANGE, facing=None, half_fov=None, size=MAP_SIZE):
    """
    적이 볼 수 있는 칸 지도 (True = 보임 = 위험)
      enemy     : 적 위치 (x, z)
      obstacles : 장애물 목록 (원래 크기, 부풀리지 않음)
      rng       : 사거리
      facing, half_fov : 포신 방향과 부채꼴 절반 각도 (None이면 360° 전부, M4/M5에서 사용)
    """
    ex, ez = float(enemy[0]), float(enemy[1])
    boxes = [_box(o) for o in obstacles]
    c = np.arange(size) + 0.5
    PX, PZ = np.meshgrid(c, c, indexing="ij")  # PX[ix, iz], PZ[ix, iz]

    cand = (PX - ex) ** 2 + (PZ - ez) ** 2 <= rng * rng  # 1) 사거리 안
    if facing is not None and half_fov is not None:  # 2) (선택) 포신 부채꼴 안
        diff = (_bearing(ex, ez, PX, PZ) - facing + 180) % 360 - 180
        cand &= np.abs(diff) <= half_fov

    vis = np.zeros((size, size), dtype=bool)
    idx = np.nonzero(cand)
    vis[idx] = ~_blocked(ex, ez, PX[idx], PZ[idx], boxes)  # 3) 직선이 안 막힘
    return vis


def can_see(a, b, obstacles, rng=ENEMY_RANGE):
    """a에서 b가 보이나? (사거리 안 + 직선 안 막힘) -> 셀25 EnemySource(can_see=...)에 넣는 용도"""
    if math.dist(a, b) > rng:
        return False
    boxes = [_box(o) for o in obstacles]
    hit = _blocked(
        float(a[0]), float(a[1]), np.array([float(b[0])]), np.array([float(b[1])]), boxes
    )
    return not bool(hit[0])


def is_visible(vis, x, z):
    """지도 좌표 (x, z)가 보이는 칸인가 (지도 밖이면 False)"""
    ix, iz = int(x), int(z)
    if 0 <= ix < vis.shape[0] and 0 <= iz < vis.shape[1]:
        return bool(vis[ix, iz])
    return False


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    import random

    # 적 (50, 50), 오른쪽에 상자 하나 (x 60~70, z 40~60)
    boxes = [{"x_min": 60, "x_max": 70, "z_min": 40, "z_max": 60}]
    v = visibility_map((50, 50), boxes, rng=100)
    print(
        "1) 상자 앞  (55, 50) :",
        is_visible(v, 55, 50),
        "  <- True 기대 (가까이, 앞에 아무것도 없음)",
    )
    print("2) 상자 뒤  (80, 50) :", is_visible(v, 80, 50), " <- False 기대 (상자에 가려짐)")
    print("3) 위쪽     (50, 80) :", is_visible(v, 50, 80), "  <- True 기대 (가린 것 없음)")
    print("4) 사거리 밖(200,50) :", is_visible(v, 200, 50), " <- False 기대 (100 넘음)")
    print("5) 상자 안  (65, 50) :", is_visible(v, 65, 50), " <- False 기대 (장애물 안)")
    print(
        "6) can_see 앞/뒤     :",
        can_see((50, 50), (55, 50), boxes),
        can_see((50, 50), (80, 50), boxes),
        " <- True False 기대",
    )

    vf = visibility_map((50, 50), [], rng=100, facing=0, half_fov=45)  # 포신 북쪽(+z), ±45°
    print(
        "7) 부채꼴 북/동      :",
        is_visible(vf, 50, 80),
        is_visible(vf, 80, 50),
        " <- True False 기대",
    )

    random.seed(0)
    many = [
        {"x_min": x, "x_max": x + 7, "z_min": z, "z_max": z + 8}
        for x, z in [(random.randint(0, 290), random.randint(0, 290)) for _ in range(25)]
    ]
    t = time.time()
    vm = visibility_map((150, 150), many, rng=150)
    ms = (time.time() - t) * 1000
    print(
        f"8) 장애물 25개 전체 지도: {ms:.0f} ms / 보이는 칸 {vm.sum()}개 / 사거리 안 칸 약 {int(math.pi * 150 * 150)}개"
    )
    print("   -> 0.55초(한 틱) 안에 충분히 다시 계산 가능하면 OK")
