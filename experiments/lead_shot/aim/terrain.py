# ============================================================
# aim/terrain.py  (지형 고도(DEM) 읽기 + 높이 / 차체 기울기 / 포신 한계 / 지형 시야)
#  - 왜 필요한가
#      1) 셀36-5 시험: 적 A가 앞이 들린 경사에 서 있어서 포신이 +1° 아래로 안 내려가 한 발도 못 쏨
#         -> 지금 조준 시간 계산은 '평지 기준 -5° ~ +10°'라고 가정 -> 경사에선 틀림
#      2) 시야(셀26)는 평면(2D)이라 언덕이 가리는 건 모름
#      3) 프로젝트 가정: "300x300 맵의 지형 고도는 안다" -> 팀원이 측정한 DEM을 씀
#  - DEM 파일: data/maps/terrain/forest_river_dem.asc  (ESRI ASCII grid, 513 x 513, 칸 0.5859375 m)
#      첫 줄 = 북쪽(z = 300), 각 줄 왼쪽 = x 0  (asc 표준 방향, 4가지 방향 중 이것만 장애물 높이와 맞음)
#      검증: 근거리·원거리 .map 의 장애물 높이(y) - DEM 높이 = 종류마다 일정 (표준편차 0.00)
#            (Rock002 +1.50, Tree003 +1.96, House002 +5.00 ... = 장애물 기준점이 물체 가운데라서 생기는 차이)
#  - 제공하는 것
#      height(x, z)              : 그 자리 땅 높이 (주변 4칸 보간)
#      slope_along(x, z, az)     : 그 자리에 서 있는 전차의 'az 방향' 앞쪽 들림 각도 (+ = 앞이 높음)
#      pitch_limits(x, z, az)    : az 방향으로 포신을 겨눌 때 실제(땅 기준) 위아래 한계
#                                  = 차체 기준 한계(-5 ~ +10, 셀37) + 그 방향 차체 들림
#      need_pitch(frm, to)       : frm 포신에서 to 전차 몸통을 겨누는 데 필요한 위아래 각도
#      terrain_clear(a, b)       : a 눈높이 -> b 몸통 사이를 지형이 안 가리나 (3D 시야, 장애물은 아직 안 넣음)
#  - 임시 값: 눈(포신) 높이 2.0 m, 겨누는 몸통 높이 1.2 m, 차체 크기 7 x 3.6 m (경사 계산용)
#  - 실행(자체 시험): python -m aim.terrain
# ============================================================
import json
import math
import re
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]                       # project_B
DEM_PATH = ROOT / "data" / "forest_river_dem.asc"

EYE_H = 2.0             # 포신(눈) 높이: 땅에서 (임시)
BODY_H = 1.2            # 겨누는 몸통 가운데 높이: 땅에서 (임시)
HALF_LEN = 3.5          # 차체 반 길이 (경사 계산할 때 앞뒤로 이만큼 떨어진 땅 높이를 봄)
HALF_WID = 1.8          # 차체 반 폭
PITCH_MIN, PITCH_MAX = -5.0, 10.0      # 차체 기준 포신 위아래 한계 (셀37 실측)
LOS_STEP = 1.0          # 지형 시야 검사 간격 (m)


def _bearing(a, b):
    """a -> b 방향 (0° = +z 북쪽, 시계방향)"""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


class Terrain:
    """DEM 한 장 (Z[i, j] = z 방향 i번째, x 방향 j번째 칸의 높이)"""

    def __init__(self, path=DEM_PATH):
        path = Path(path)
        t0 = time.perf_counter()
        cache = path.with_suffix(".npy")
        head = self._read_header(path)
        if cache.exists() and cache.stat().st_mtime >= path.stat().st_mtime:
            Z = np.load(cache)                                   # 두 번째부터는 빠르게
        else:
            raw = np.loadtxt(path, skiprows=6)
            Z = raw[::-1, :].copy()                               # 첫 줄 = 북쪽 -> 뒤집어서 i = z 방향
            np.save(cache, Z)
        nod = head.get("nodata_value", -9999)
        if (Z == nod).any():
            print(f"[지형] 빈칸(NODATA) {int((Z == nod).sum())}개 -> 평균 높이로 채움")
            Z[Z == nod] = Z[Z != nod].mean()
        self.Z = Z
        self.cell = float(head["cellsize"])
        self.x0 = float(head.get("xllcenter", head.get("xllcorner", 0.0)))
        self.z0 = float(head.get("yllcenter", head.get("yllcorner", 0.0)))
        self.nz, self.nx = Z.shape
        self.size = (self.nx - 1) * self.cell                    # 300 m
        self.load_ms = (time.perf_counter() - t0) * 1000

    @staticmethod
    def _read_header(path):
        head = {}
        with open(path, encoding="utf-8") as f:
            for _ in range(6):
                k, v = f.readline().split()
                head[k.lower()] = float(v)
        return head

    # ---------------- 높이 ----------------
    def heights(self, xs, zs):
        """여러 점 높이 한꺼번에 (numpy 배열, 주변 4칸 보간, 맵 밖은 가장자리 값)"""
        fx = np.clip((np.asarray(xs, float) - self.x0) / self.cell, 0, self.nx - 1.000001)
        fz = np.clip((np.asarray(zs, float) - self.z0) / self.cell, 0, self.nz - 1.000001)
        j, i = fx.astype(int), fz.astype(int)
        ax, az = fx - j, fz - i
        Z = self.Z
        return (Z[i, j] * (1 - ax) * (1 - az) + Z[i, j + 1] * ax * (1 - az)
                + Z[i + 1, j] * (1 - ax) * az + Z[i + 1, j + 1] * ax * az)

    def height(self, x, z):
        return float(self.heights([x], [z])[0])

    # ---------------- 경사 ----------------
    def slope_along(self, x, z, az):
        """
        (x, z)에 선 전차가 az 방향으로 앞이 얼마나 들렸나 (°, + = 앞이 높음)
          전차는 차체 크기만 한 땅 위에 놓이니까, 앞뒤 HALF_LEN 떨어진 높이 차로 계산
          (차체 방향과 상관없이 '땅이 그 방향으로 얼마나 기울었나' = 포신을 그 방향으로 돌렸을 때 기울기)
        """
        dx, dz = math.sin(math.radians(az)), math.cos(math.radians(az))
        hf = self.height(x + dx * HALF_LEN, z + dz * HALF_LEN)
        hb = self.height(x - dx * HALF_LEN, z - dz * HALF_LEN)
        return math.degrees(math.atan2(hf - hb, 2 * HALF_LEN))

    def pitch_limits(self, x, z, az):
        """az 방향으로 겨눌 때 실제(땅 기준) 포신 위아래 한계 = 차체 기준 한계 + 그 방향 들림"""
        s = self.slope_along(x, z, az)
        return PITCH_MIN + s, PITCH_MAX + s

    # ---------------- 조준 각도 ----------------
    def need_pitch(self, frm, to, eye=EYE_H, body=BODY_H):
        """frm 포신(땅 + eye)에서 to 몸통(땅 + body)을 겨누는 위아래 각도 (°)"""
        d = max(math.dist(frm, to), 1e-3)
        dy = (self.height(*to) + body) - (self.height(*frm) + eye)
        return math.degrees(math.atan2(dy, d))

    def can_aim(self, frm, to):
        """frm 전차가 to 전차를 포신 한계 안에서 겨눌 수 있나 -> (가능?, 필요 각도, (최소, 최대))"""
        az = _bearing(frm, to)
        need = self.need_pitch(frm, to)
        lo, hi = self.pitch_limits(frm[0], frm[1], az)
        return lo <= need <= hi, need, (lo, hi)

    # ---------------- 지형 시야 (3D) ----------------
    def terrain_clear(self, a, b, eye=EYE_H, body=BODY_H, step=LOS_STEP):
        """
        a 눈높이 -> b 몸통 직선을 지형이 안 가리나 (True = 보임)
          직선 위를 step 간격으로 보면서 '그 자리 땅 높이 > 시선 높이' 인 곳이 있으면 가려짐
          (장애물 높이는 셀40에서 같이 넣음, 지금은 땅만)
        """
        d = math.dist(a, b)
        n = max(2, int(d / step) + 1)
        t = np.linspace(0.0, 1.0, n)[1:-1]                        # 양 끝(전차 자리)은 빼고
        if len(t) == 0:
            return True
        xs = a[0] + (b[0] - a[0]) * t
        zs = a[1] + (b[1] - a[1]) * t
        ya = self.height(*a) + eye
        yb = self.height(*b) + body
        sight = ya + (yb - ya) * t
        return bool(np.all(self.heights(xs, zs) < sight))

    def terrain_margin(self, a, b, eye=EYE_H, body=BODY_H, step=LOS_STEP):
        """시선과 지형 사이 가장 좁은 틈 (m, 음수면 그만큼 땅이 시선을 넘어섬 = 가려짐)"""
        d = math.dist(a, b)
        n = max(2, int(d / step) + 1)
        t = np.linspace(0.0, 1.0, n)[1:-1]
        if len(t) == 0:
            return float("inf")
        xs = a[0] + (b[0] - a[0]) * t
        zs = a[1] + (b[1] - a[1]) * t
        ya = self.height(*a) + eye
        yb = self.height(*b) + body
        return float(np.min(ya + (yb - ya) * t - self.heights(xs, zs)))


_TERRAIN = None


def get_terrain(path=DEM_PATH):
    """한 번만 읽어서 계속 씀 (서버에서 매 틱 부르기 좋게)"""
    global _TERRAIN
    if _TERRAIN is None:
        _TERRAIN = Terrain(path)
    return _TERRAIN


# ---------------- 자체 시험 ----------------
def _check_map(T, map_path):
    """.map 파일 장애물 높이 - DEM 높이 가 종류마다 일정한지 (= DEM 방향·높이가 맞는지)"""
    m = json.loads(Path(map_path).read_text(encoding="utf-8"))
    by = defaultdict(list)
    for o in m.get("obstacles", []):
        p = o["position"]
        by[re.sub(r"_\d+$", "", o["prefabName"])].append(p["y"] - T.height(p["x"], p["z"]))
    worst = 0.0
    print(f"  [{Path(map_path).name}] 장애물 {sum(len(v) for v in by.values())}개")
    for k, v in sorted(by.items()):
        v = np.array(v)
        worst = max(worst, v.std())
        print(f"     {k:10s} {len(v):3d}개  장애물 높이 - 땅 = {v.mean():+.2f} m (흩어짐 {v.std():.3f})")
    return worst


if __name__ == "__main__":
    print("[지형 자체 시험]")
    if not DEM_PATH.exists():
        sys.exit(f"  DEM 파일이 없음: {DEM_PATH}\n  -> 받은 dem.asc 를 이 이름으로 복사해 주세요")
    T = get_terrain()
    print(f"1) DEM 읽기: {T.nx} x {T.nz} 칸, 칸 {T.cell:.4f} m, 맵 0 ~ {T.size:.0f} m, "
          f"높이 {T.Z.min():.2f} ~ {T.Z.max():.2f} m ({T.load_ms:.0f} ms)")

    # 2) 장애물 높이로 방향·높이 검증 (map 파일이 있으면)
    cands = list((ROOT / "data" / "maps").rglob("*.map")) + list(Path.home().glob("Documents/Tank Challenge/*.map"))
    if cands:
        print("2) .map 장애물 높이로 검증 (흩어짐이 0에 가까우면 DEM이 정확함)")
        worst = max(_check_map(T, p) for p in cands)
        print(f"   -> 가장 큰 흩어짐 {worst:.3f} m  {'OK' if worst < 0.05 else '확인 필요'}")
    else:
        print("2) .map 파일을 못 찾아서 장애물 검증은 건너뜀 (data/maps 아래에 두면 같이 확인)")

    # 3) 시험 배치 자리 높이
    spots = {"우리 출발 A (120,10)": (120, 10), "우리 출발 B (105,10)": (105, 10),
             "적 A (180,75)": (180, 75), "적 C (200,90)": (200, 90), "숨은 자리 (124.9,22.2)": (124.9, 22.2)}
    print("3) 자리별 땅 높이")
    for k, p in spots.items():
        print(f"     {k:22s} {T.height(*p):6.2f} m")

    # 4) 셀36-5 시험 재현: 적 A가 우리(120,25.6)를 겨눌 때
    us, en = (120.0, 25.6), (180.0, 75.0)
    ok, need, (lo, hi) = T.can_aim(en, us)
    s = T.slope_along(en[0], en[1], _bearing(en, us))
    print(f"4) 적 A -> 우리: 그 방향 차체 들림 {s:+.1f}° -> 포신 실제 한계 {lo:+.1f}° ~ {hi:+.1f}° / "
          f"필요 {need:+.1f}° -> {'겨눌 수 있음' if ok else '못 겨눔 (아래로 부족)'}")
    print("   (시험 로그: 적 포신이 0.8~1.1°에서 더 안 내려감)")
    ok2, need2, (lo2, hi2) = T.can_aim(us, en)
    print(f"   우리 -> 적 A: 한계 {lo2:+.1f}° ~ {hi2:+.1f}° / 필요 {need2:+.1f}° -> {'겨눌 수 있음' if ok2 else '못 겨눔'}")

    # 5) 지형 시야: 평지 배치 / 언덕 너머
    m1 = T.terrain_margin(us, en)
    a, b = (175.0, 35.0), (215.0, 35.0)                       # (195, 35) 언덕(약 16 m) 양쪽
    m2 = T.terrain_margin(a, b)
    print(f"5) 지형 시야: 우리(120,25.6) -> 적 A  틈 {m1:+.1f} m -> {'보임' if m1 > 0 else '가려짐'}")
    print(f"             (175,35) -> (215,35) 언덕 너머  틈 {m2:+.1f} m -> {'보임' if m2 > 0 else '가려짐'}")

    # 6) 속도 (서버에서 매 틱 써도 되는지)
    t0 = time.perf_counter()
    for _ in range(1000):
        T.terrain_clear(us, en)
    t_los = (time.perf_counter() - t0)
    t0 = time.perf_counter()
    for _ in range(1000):
        T.can_aim(en, us)
    t_aim = (time.perf_counter() - t0)
    print(f"6) 속도: 지형 시야 1회 {t_los:.3f} ms / 조준 가능 판단 1회 {t_aim:.3f} ms")

    assert m1 > 0 and m2 < 0 and not ok, "자체 시험 실패"
    print("[통과] 지형 자체 시험")