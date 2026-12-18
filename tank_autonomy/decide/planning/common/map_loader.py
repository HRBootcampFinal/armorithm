# ============================================================
# 셀5-1: tank_autonomy/decide/planning/common/map_loader.py
#  - 지도 json을 읽어서 파이썬 객체(MapData)로 바꿔줌
#  - 읽으면서 잘못된 값(맵 밖 좌표, 뒤집힌 박스 등)을 검사
#  - 추가(M2): 위험 구역(danger_zones) = 들어가면 '위험' 신호가 나는 동그라미
#  - 단독 실행: python -m tank_autonomy.decide.planning.common.map_loader
# ============================================================
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from tank_autonomy.decide.planning.common.config import DEFAULT_MAP
from tank_autonomy.decide.planning.common.sample_maps import SAMPLE_MAPS


# ---------------- 데이터 구조 ----------------
@dataclass
class Obstacle:
    """장애물(집) 하나 = 위에서 본 사각형 박스"""

    name: str
    x_min: float
    x_max: float
    z_min: float
    z_max: float

    def contains(self, x, z):
        """점 (x, z)가 박스 안에 있으면 True"""
        return self.x_min <= x <= self.x_max and self.z_min <= z <= self.z_max


@dataclass
class Checkpoint:
    """진지 하나 = 중심점 + 도착 판정 반경"""

    id: str
    x: float
    z: float
    radius: float = 5.0
    type: str = "cover"  # cover(엄폐) / concealment(은폐)
    note: str = ""

    @property
    def pos(self):
        return (self.x, self.z)


@dataclass
class DangerZone:
    """위험 구역 = 이 동그라미 안에 들어가면 '위험' 신호 (M2에서 적 대신 쓰는 가짜 신호)"""

    id: str
    x: float
    z: float
    radius: float
    note: str = ""

    @property
    def pos(self):
        return (self.x, self.z)

    def contains(self, p):
        """점 p가 동그라미 안이면 True"""
        return math.dist(p, self.pos) <= self.radius


@dataclass
class MapData:
    """지도 전체"""

    name: str
    map_size: float
    start: tuple
    goal: tuple
    obstacles: list = field(default_factory=list)  # Obstacle 리스트
    checkpoints: list = field(default_factory=list)  # Checkpoint 리스트
    danger_zones: list = field(default_factory=list)  # DangerZone 리스트
    description: str = ""


# ---------------- 검사 함수 ----------------
def _check_inside_map(name, x, z, size):
    """좌표가 맵(0~size) 안인지 검사"""
    if not (0 <= x <= size and 0 <= z <= size):
        raise ValueError(f"{name} 좌표 ({x}, {z})가 맵 범위(0~{size}) 밖이에요")


def _check_not_in_obstacle(name, x, z, obstacles):
    """좌표가 장애물 박스 안에 들어가 있지 않은지 검사"""
    for o in obstacles:
        if o.contains(x, z):
            raise ValueError(f"{name} ({x}, {z})가 장애물 {o.name} 안에 있어요")


# ---------------- 불러오기 ----------------
def load_map(path: str | Path | None = None) -> MapData:
    """
    지도 json을 읽어 MapData로 반환
    path를 안 주면 config.DEFAULT_MAP(test_map_01.json)을 읽음
    """
    path = Path(path) if path else DEFAULT_MAP
    if path.exists():
        with open(path, encoding="utf-8") as f:
            raw = json.load(f)
    elif path.stem in SAMPLE_MAPS:  # 파일이 없으면 코드에 들어 있는 시험 지도
        raw = SAMPLE_MAPS[path.stem]
    else:
        raise FileNotFoundError(f"지도 파일이 없어요: {path}")

    size = float(raw.get("map_size", 300))

    # 1) 장애물
    obstacles = []
    for i, o in enumerate(raw.get("obstacles", [])):
        ob = Obstacle(
            name=o.get("name", f"obs_{i:02d}"),
            x_min=float(o["x_min"]),
            x_max=float(o["x_max"]),
            z_min=float(o["z_min"]),
            z_max=float(o["z_max"]),
        )
        if ob.x_min >= ob.x_max or ob.z_min >= ob.z_max:
            raise ValueError(f"장애물 {ob.name}의 min이 max보다 크거나 같아요")
        _check_inside_map(ob.name + " (min)", ob.x_min, ob.z_min, size)
        _check_inside_map(ob.name + " (max)", ob.x_max, ob.z_max, size)
        obstacles.append(ob)

    # 2) 출발점 / 목적지
    start = (float(raw["start"][0]), float(raw["start"][1]))
    goal = (float(raw["goal"][0]), float(raw["goal"][1]))
    for nm, p in (("출발점", start), ("목적지", goal)):
        _check_inside_map(nm, p[0], p[1], size)
        _check_not_in_obstacle(nm, p[0], p[1], obstacles)

    # 3) 진지 (없어도 됨)
    checkpoints = []
    ids = set()
    for i, c in enumerate(raw.get("checkpoints", [])):
        cp = Checkpoint(
            id=c.get("id", f"CP{i + 1}"),
            x=float(c["x"]),
            z=float(c["z"]),
            radius=float(c.get("radius", 5.0)),
            type=c.get("type", "cover"),
            note=c.get("note", ""),
        )
        if cp.id in ids:
            raise ValueError(f"진지 id {cp.id}가 중복돼요")
        ids.add(cp.id)
        _check_inside_map(cp.id, cp.x, cp.z, size)
        _check_not_in_obstacle(cp.id, cp.x, cp.z, obstacles)
        checkpoints.append(cp)

    # 4) 위험 구역 (없어도 됨)
    danger_zones = []
    for i, d in enumerate(raw.get("danger_zones", [])):
        dz = DangerZone(
            id=d.get("id", f"DZ{i + 1}"),
            x=float(d["x"]),
            z=float(d["z"]),
            radius=float(d["radius"]),
            note=d.get("note", ""),
        )
        if dz.radius <= 0:
            raise ValueError(f"위험 구역 {dz.id}의 반경은 0보다 커야 해요")
        _check_inside_map(dz.id, dz.x, dz.z, size)
        if dz.contains(start):
            raise ValueError(f"출발점이 위험 구역 {dz.id} 안에 있어요 (출발하자마자 신호가 나요)")
        danger_zones.append(dz)

    return MapData(
        name=raw.get("name", path.stem),
        map_size=size,
        start=start,
        goal=goal,
        obstacles=obstacles,
        checkpoints=checkpoints,
        danger_zones=danger_zones,
        description=raw.get("description", ""),
    )


# ---------------- 단독 실행: 읽은 내용 확인 ----------------
if __name__ == "__main__":
    import sys

    m = load_map(sys.argv[1] if len(sys.argv) > 1 else None)
    print(f"[지도] {m.name}  (크기 {m.map_size:.0f})")
    print(f"  설명: {m.description}")
    print(f"  출발점 {m.start}  ->  목적지 {m.goal}")
    print(f"  장애물 {len(m.obstacles)}개")
    for o in m.obstacles:
        print(f"    {o.name}: x {o.x_min:.0f}~{o.x_max:.0f}, z {o.z_min:.0f}~{o.z_max:.0f}")
    print(f"  진지 {len(m.checkpoints)}개")
    for c in m.checkpoints:
        print(f"    {c.id}: ({c.x:.0f}, {c.z:.0f})  반경 {c.radius:.0f}  {c.type}  {c.note}")
    print(f"  위험 구역 {len(m.danger_zones)}개")
    for d in m.danger_zones:
        print(f"    {d.id}: 중심 ({d.x:.0f}, {d.z:.0f})  반경 {d.radius:.0f}  {d.note}")
