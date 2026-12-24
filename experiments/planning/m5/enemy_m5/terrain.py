"""지형(DEM) 조회: 높이, 경사, 물/급경사 판정.

dem/dem.asc (ESRI ASCII grid, 513x513, 0.586 m, 첫 줄 = 북쪽 z=300) 를 읽습니다.
  - 확인: longdist.map 나무·벽 128개의 y 와 DEM 높이 차가 평균 1.8m, 표준편차 1.0m (행 순서를 반대로 읽으면 표준편차 4.8m)
  - 적 /info enemyPos.y 는 DEM 높이와 거의 같음 (평지 DEM 8.4~8.7, 로그 평지 y ≈ 8.6)
파일이 없으면 TERRAIN = None 이고, 지형 검사는 모두 통과(제한 없음)로 처리합니다.

사용
  from terrain import load_terrain
  T = load_terrain("dem/dem.asc")
  T.height(x, z), T.slope(x, z), T.is_water(x, z)
"""

import math
import os

import numpy as np


class Terrain:
    def __init__(self, path, water_y=6.0):
        hdr = {}
        with open(path, encoding="utf-8") as f:
            for _ in range(6):
                k, v = f.readline().split()
                hdr[k.lower()] = float(v)
        a = np.loadtxt(path, skiprows=6)
        self.h = a[::-1].copy()  # [iz, ix], iz=0 이 z=0 (남쪽)
        self.cs = hdr["cellsize"]
        self.x0 = hdr.get("xllcenter", hdr.get("xllcorner", 0.0))
        self.z0 = hdr.get("yllcenter", hdr.get("yllcorner", 0.0))
        self.nz, self.nx = self.h.shape
        gz, gx = np.gradient(self.h, self.cs)
        self.s = np.degrees(np.arctan(np.hypot(gx, gz)))  # 경사 (도)
        self.water_y = water_y

    def _idx(self, x, z):
        i = round((z - self.z0) / self.cs)
        j = round((x - self.x0) / self.cs)
        return min(max(i, 0), self.nz - 1), min(max(j, 0), self.nx - 1)

    def inside(self, x, z):
        return (
            self.x0 <= x <= self.x0 + (self.nx - 1) * self.cs
            and self.z0 <= z <= self.z0 + (self.nz - 1) * self.cs
        )

    def height(self, x, z):
        """쌍선형 보간 높이."""
        fx = min(max((x - self.x0) / self.cs, 0.0), self.nx - 1.001)
        fz = min(max((z - self.z0) / self.cs, 0.0), self.nz - 1.001)
        j, i = int(fx), int(fz)
        tx, tz = fx - j, fz - i
        h = self.h
        return float(
            (h[i, j] * (1 - tx) + h[i, j + 1] * tx) * (1 - tz)
            + (h[i + 1, j] * (1 - tx) + h[i + 1, j + 1] * tx) * tz
        )

    def slope(self, x, z):
        return float(self.s[self._idx(x, z)])

    def max_slope(self, x, z, r):
        """(x, z) 반경 r 안의 최대 경사 (차체 크기만큼 둘러봄)."""
        i, j = self._idx(x, z)
        k = max(1, math.ceil(r / self.cs))
        return float(self.s[max(i - k, 0) : i + k + 1, max(j - k, 0) : j + k + 1].max())

    def min_height(self, x, z, r):
        i, j = self._idx(x, z)
        k = max(1, math.ceil(r / self.cs))
        return float(self.h[max(i - k, 0) : i + k + 1, max(j - k, 0) : j + k + 1].min())

    def is_water(self, x, z, r=0.0):
        """높이가 water_y 보다 낮으면 물(강·연못)로 봄. r > 0 이면 반경 r 안에 물이 하나라도 있으면 True."""
        return (self.min_height(x, z, r) if r > 0 else self.height(x, z)) < self.water_y


def load_terrain(path, water_y=6.0):
    if not path:
        return None
    if not os.path.isabs(path):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), path)
    if not os.path.exists(path):
        print(f"[지형] {path} 없음 → 지형(경사·물) 고려 안 함")
        return None
    t = Terrain(path, water_y)
    print(
        f"[지형] {os.path.basename(path)} {t.nx}x{t.nz}, {t.cs:.3f} m, 높이 {t.h.min():.1f}~{t.h.max():.1f} m 읽음"
    )
    return t
