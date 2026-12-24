# ============================================================
# 셀47-3: experiments/planning/m5/make_m5_map.py  (M5-2 맵 만들기: data/maps/m5_far.map + 확인 그림)
#  - 사용자 결정 (2026-12-22): 물체는 House002, Tree004, Rock002 만 / 진지 없음 / 길목 장애물 + 적이 5초쯤 가려지는 장애물
#  - 바탕: far_map 의 House002 12채, Tree004 73그루는 그대로 (팀원 적 코드도 이 자리로 시험했음)
#          Tree002, Tree003, Wall002 는 뺌 (사용자 결정)
#  - 가림 장애물 (적 영역 안, 집 10 m 높이 = 그 뒤는 멀리서 안 보임)
#      tank_autonomy/decide/planning/m5/world.py 의 HIDE_WALL (집 4채, x 40 남북) / HIDE_LANE (그 서쪽 능선 꼭대기 길 40 m)
#      후보 약 1400곳 중 '우리 최단경로에서 가림 길이 잘 보이는데, 벽이 다른 곳을 가장 덜 가리는' 자리
#      길 3.5초 + 가운데 멈춤 1초 (world.HIDE_STOP) + 능선을 오르내리는 동안 = 약 5 ~ 7초 안 보임
#  - 길목 장애물 (적 영역 밖): Rock002 3개씩 묶음 (가로 약 15 m, 높이 3 m = 우리 포탑 2.3 m 를 가림)
#      ROCK_SPOTS: 적 영역에서 약 100 ~ 150 m 띠 위에 손으로 고른 11곳 (강 동쪽, 강 서쪽, 도착 쪽). 물·급경사면 10 m 안에서 옮김
#      묶음의 긴 쪽이 적 영역을 향하게 = 적 쪽에서 봤을 때 뒤에 숨을 자리
#  - 확인: 가림 길 위 적이 우리 최단경로의 여러 자리에서 몇 초 가려지는지 계산해서 출력, 그림 logs/M5/m5_2_map.png
#  - 실행: python -m experiments.planning.m5.make_m5_map
# ============================================================
import itertools
import json
import math

import numpy as np

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.map_loader import MapData
from tank_autonomy.decide.planning.common.smoothing import smooth_path
from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
from tank_autonomy.decide.planning.common.water import is_water
from tank_autonomy.decide.planning.m5 import prefabs as pf
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.sight import Sight

SRC = ROOT / "data" / "maps" / "far_map.map"
OUT = ROOT / "data" / "maps" / f"{w.MAP_NAME}.map"
FIG = ROOT / "logs" / "M5" / "m5_2_map.png"
KEEP = ("House002", "Tree004")
HALF_H = {"House002": 5.00, "Tree004": 1.52, "Rock002": 1.50}

# 가림 장애물: (상자 가운데 x, z, 돌림 °). 0° = 가로 7 x 세로 8 (세로로 쌓음), 90° = 가로 8 x 세로 7 (가로로 쌓음)
HIDE_WALLS = {
    "능선 벽": [(x, z, 0) for x, z in w.HIDE_WALL]
}  # tank_autonomy/decide/planning/m5/world.py 에 있는 값 (적 복사본도 같이 씀)
HIDE_LANES = {"능선 벽": w.HIDE_LANE}
ROCK_SPOTS = [  # 길목 바위 묶음 자리 (적 영역에서 약 100 ~ 150 m 띠, 강 동쪽 -> 강 서쪽 -> 도착 쪽). 물·급경사면 10 m 안에서 옮김
    (272.0, 72.0),
    (268.0, 115.0),
    (262.0, 158.0),
    (186.0, 172.0),
    (200.0, 206.0),
    (165.0, 240.0),
    (134.0, 228.0),
    (120.0, 270.0),
    (85.0, 262.0),
    (45.0, 258.0),
    (25.0, 255.0),
]
# 셀48-4: 위험 구간 숨을 자리 바위 (150, 122)·(108, 172) 도 넣어 봤으나 둘 다 깔때기 길을 막아 경로가 적 영역 안까지 밀림 -> 뺌 (집 기둥 (137, 158) 과 깔때기 벽이 숨을 자리)
# 셀48-4: 깔때기 벽 (사용자 2026-12-22 '우리 전차가 너무 빨리 지나가 적 견제·판단 장면이 안 나옴' -> 위험 구간을 길고 진하게)
#   연못 북쪽 (150, 175) 에서 강 건너 (207, 232) 까지 집 14채 (6 m 간격, 강 안 몇 채는 물에 잠김: 강은 얕아서 전차가 건넘)
#   전: 최단경로 378 m 중 위험 구간(적 자리 한 곳이라도 맞힐 수 있음) 141 m, 적 자리 30% 넘게 맞힐 수 있는 곳 0 m, 최대 28%
#   후: 388 m 중 182 m, 30% 넘는 곳 99 m, 최대 58% (적 영역에 32 m 까지 다가감)
FUNNEL = (
    (150.0, 175.0),
    (207.0, 232.0),
)  # 강 둑 (185, 210) 에서 멈추면 그 옆 얕은 강으로 돌아감 -> 강 건너편 둑까지
FUNNEL_STEP = 6.0
TREE_CLEAR = 6.0  # 새 집·바위에서 이만큼 안의 나무는 뺌


def obj(kind, x, z, rot, i):
    """상자 가운데 (x, z) 로 원하는 물체 -> .map 항목 (House002 는 상자 가운데가 위치에서 치우쳐 있으므로 거꾸로 계산)"""
    T = get_terrain()
    cx, cz = pf.PREFABS[kind]["center"]
    a = math.radians(rot)
    px, pz = x - (cx * math.cos(a) + cz * math.sin(a)), z - (-cx * math.sin(a) + cz * math.cos(a))
    h = a / 2
    sx, sz = pf.PREFABS[kind]["size"]
    if rot % 180:
        sx, sz = sz, sx
    ground = min(
        T.height(x + dx * sx / 2, z + dz * sz / 2) for dx in (-1, 0, 1) for dz in (-1, 0, 1)
    )  # 비탈이면 낮은 쪽에 맞춰 묻음 (뜨지 않게)
    return {
        "prefabName": f"{kind}_{i}",
        "position": {"x": round(px, 3), "y": round(ground + HALF_H[kind], 3), "z": round(pz, 3)},
        "rotation": {"x": 0.0, "y": round(math.sin(h), 7), "z": 0.0, "w": round(math.cos(h), 7)},
    }


def slope(x, z, r=6.0):
    T = get_terrain()
    h = T.height(x, z)
    return max(
        math.degrees(math.atan(abs(T.height(x + r * math.sin(a), z + r * math.cos(a)) - h) / r))
        for a in np.arange(0, 2 * math.pi, math.pi / 4)
    )


def straight_route(objs):
    """물체를 피하는 최단경로 (확인용, 물은 지나갈 수 있음)"""
    every = [pf.box(o) for o in objs]
    g = build_grid(MapData("m5", 300, w.START, w.FINISH, every), inflate=3.0)
    r = astar(g, w.START, w.FINISH)
    return smooth_path(g, r.cells, w.START, w.FINISH) if r.found else [w.START, w.FINISH]


def resample(pts, step):
    out = [pts[0]]
    for a, b in itertools.pairwise(pts):
        n = max(1, int(math.dist(a, b) / step))
        out += [
            (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)
        ]
    return out


def pick_rocks(objs, route=None):
    """길목 바위 묶음 자리: ROCK_SPOTS 를 물·급경사(8° 넘음)·다른 물체(20 m)에서 피해 가장 가까운 곳으로 옮김"""
    taken = [
        ((b.x_min + b.x_max) / 2, (b.z_min + b.z_max) / 2)
        for b in (pf.box(o) for o in objs if not o["prefabName"].startswith("Tree"))
    ]
    out = []
    for sx, sz in ROCK_SPOTS:
        best = None
        for dx in range(-10, 11, 2):
            for dz in range(-10, 11, 2):
                x, z = sx + dx, sz + dz
                if (
                    any(is_water(x + a, z + b) for a in (-9, 0, 9) for b in (-9, 0, 9))
                    or slope(x, z) > 8.0
                ):
                    continue
                if any(math.dist((x, z), q) < 20.0 for q in taken):
                    continue
                d = math.hypot(dx, dz)
                if best is None or d < best[0]:
                    best = (d, (x, z))
        if best is None:
            print(f"  [바위] {(sx, sz)} 근처에 둘 곳 없음 -> 뺌")
            continue
        out.append(best[1])
    return out


def rock_cluster(x, z):
    """3개 묶음: 적 영역 쪽(가장 가까운 영역 점)을 향하는 면이 길게"""
    best, near = math.inf, None
    for px in np.linspace(0, 130, 131):
        for pz in np.linspace(0, 140, 141):
            if w.in_area(px, pz):
                d = math.hypot(px - x, pz - z)
                if d < best:
                    best, near = d, (px, pz)
    bx, bz = near[0] - x, near[1] - z
    L = math.hypot(bx, bz)
    ux, uz = -bz / L, bx / L  # 적 방향에 직각
    rot = 0 if abs(ux) >= abs(uz) else 90  # Rock002 0° = 가로 5 x 세로 4 -> 가로로 늘어설 때 0°
    step = 5.0
    return [(x + k * step * ux, z + k * step * uz, rot) for k in (-1, 0, 1)]


def build():
    base = json.loads(SRC.read_text(encoding="utf-8"))["obstacles"]
    objs = [o for o in base if o["prefabName"].rsplit("_", 1)[0] in KEEP]
    n = len(objs)
    for wall in HIDE_WALLS.values():
        for x, z, rot in wall:
            n += 1
            objs.append(obj("House002", x, z, rot, n) | {"_hide": True})
    (ax, az), (bx, bz) = FUNNEL
    k_n = int(math.dist(*FUNNEL) / FUNNEL_STEP) + 1
    for k in range(k_n):
        n += 1
        objs.append(
            obj("House002", ax + (bx - ax) * k / (k_n - 1), az + (bz - az) * k / (k_n - 1), 0, n)
        )
    route = straight_route(objs)
    rocks = pick_rocks(objs, route)
    for x, z in rocks:
        for rx, rz, rot in rock_cluster(x, z):
            n += 1
            objs.append(obj("Rock002", rx, rz, rot, n))
    solid = [pf.box(o) for o in objs if not o["prefabName"].startswith("Tree")]
    keep = []
    for o in objs:
        if o["prefabName"].startswith("Tree"):
            p = (o["position"]["x"], o["position"]["z"])
            if any(
                math.hypot(
                    max(b.x_min - p[0], 0, p[0] - b.x_max), max(b.z_min - p[1], 0, p[1] - b.z_max)
                )
                < TREE_CLEAR
                for b in solid
            ):
                continue
            if any(_seg_dist(p, a, z, LANE_EXT) < LANE_TREE_CLEAR for a, z in HIDE_LANES.values()):
                continue  # 가림 길(양 끝 LANE_EXT m 더) 옆 나무는 뺌: 적이 나무를 피하게 한 뒤 입구에서 자꾸 막힘 (모의 2026-12-22)
        if o["prefabName"].startswith("Tree") and w.in_area(
            o["position"]["x"], o["position"]["z"], AREA_TREE_PAD
        ):
            p = (o["position"]["x"], o["position"]["z"])
            if any(
                q["prefabName"].startswith("Tree")
                and math.dist(p, (q["position"]["x"], q["position"]["z"])) < AREA_TREE_GAP
                for q in keep
            ):
                continue  # 적 영역 안 나무 덤불: 가까운 나무끼리는 하나만 남김 (적이 나무 사이 틈으로 들어갔다 끼임, 실제 실행 2026-12-22)
        keep.append(o)
    for i, o in enumerate(keep, 1):  # 이름 번호를 다시 매김 (종류_번호)
        o["prefabName"] = f"{o['prefabName'].rsplit('_', 1)[0]}_{i}"
    return {"terrainIndex": 5, "obstacles": keep}, rocks


LANE_TREE_CLEAR = 8.0  # 가림 길에서 이 거리 안 나무는 뺌
AREA_TREE_PAD = 10.0  # 적 영역 (+ 이만큼) 안 나무는
AREA_TREE_GAP = 12.0  # 서로 이 거리보다 가까우면 하나만 남김 (8 m 일 때 적이 실제로 나무에 붙어 섬. 적 경로 여유 4 m x 2 + 차체 폭 4 m)
LANE_EXT = 14.0  # 길 양 끝으로 이만큼 더 (적 복사본의 입구 바깥 점 HIDE_APPROACH 12 m + 여유)


def _seg_dist(p, a, b, ext=0.0):
    """점 p 에서 선분 a-b (양 끝 ext m 늘림) 까지 거리"""
    ax, az, bx, bz = *a, *b
    L = math.hypot(bx - ax, bz - az)
    ux, uz = (bx - ax) / L, (bz - az) / L
    s = max(-ext, min(L + ext, (p[0] - ax) * ux + (p[1] - az) * uz))
    return math.hypot(p[0] - (ax + s * ux), p[1] - (az + s * uz))


def lane_open(S, lane, us):
    """집이 없을 때 이 자리에서 가림 길이 보이는 비율"""
    P = resample(lane, 4.0)
    return float(np.mean([S.exposed(us, p) for p in P]))


def hidden_seconds(S, lane, viewers, v=w.ENEMY_V):
    """뷰어마다: 적이 가림 길을 따라가는 동안 '포탑이 다 보이지 않는' 가장 긴 연속 시간 (초)"""
    P = resample(lane, 1.0)
    out = []
    for us in viewers:
        best = run = 0
        for p in P:
            if S.exposed(us, p):
                run = 0
            else:
                run += 1
                best = max(best, run)
        out.append(best / v)
    return out


def check(m):
    S = Sight(m["obstacles"])
    route = straight_route(m["obstacles"])
    viewers = [p for p in resample(route, 10.0) if 60.0 <= w.area_gap(p)]
    print(
        f"[확인] 최단경로 {sum(math.dist(a, b) for a, b in itertools.pairwise(route)):.0f} m, 적 영역에 가장 가까운 곳 {min(w.area_gap(p) for p in resample(route, 2.0)):.0f} m"
    )
    res = {}
    bare = Sight([o for o in m["obstacles"] if not o.get("_hide")])
    for name, lane in HIDE_LANES.items():
        L = sum(math.dist(a, b) for a, b in itertools.pairwise(lane))
        V = [
            us for us in viewers if lane_open(bare, lane, us) > 0.6
        ]  # 벽이 없으면 이 길이 잘 보이는 자리만
        sec, sec0 = (
            [s + w.HIDE_STOP for s in hidden_seconds(S, lane, V)],
            hidden_seconds(bare, lane, V),
        )
        res[name] = sec
        print(
            f"  가림 길 '{name}' {L:.0f} m (적 {L / w.ENEMY_V:.1f}초 + 멈춤 {w.HIDE_STOP:.0f}초): 벽이 없으면 길이 잘 보이는 최단경로 자리 {len(V)}곳"
        )
        print(
            f"    벽 있음 (멈춤 포함): 가장 긴 연속 가림 최소 {min(sec):.1f}초 / 중간 {np.median(sec):.1f}초 / 5초 이상 {sum(s >= 5.0 for s in sec)}곳"
        )
        print(f"    벽 없음: 가장 긴 연속 가림 최대 {max(sec0):.1f}초  (= 가림은 벽 때문)")
    cells = [(x, z) for x in range(5, 130, 10) for z in range(5, 140, 10) if w.in_area(x, z)]
    mid = viewers[::3]
    seen = [sum(S.exposed(us, c) for c in cells) / len(cells) for us in mid]
    print(
        f"  적 영역이 보이는 비율 (최단경로 {len(mid)}자리, 영역 {len(cells)}칸): 최소 {min(seen) * 100:.0f}% / 중간 {np.median(seen) * 100:.0f}% / 최대 {max(seen) * 100:.0f}%"
    )
    T = get_terrain()
    ey = T.height(*w.ENEMY_START)
    print(
        f"  적 시작 {w.ENEMY_START}: 경사 {slope(*w.ENEMY_START):.1f}°, 가장 가까운 물체 "
        f"{min(math.dist(w.ENEMY_START, (o['position']['x'], o['position']['z'])) for o in m['obstacles']):.1f} m, 높이 {ey:.1f} m"
    )
    return route, viewers, res


def draw(m, rocks, route, viewers):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle

    plt.rcParams["font.family"] = "Malgun Gothic"
    T = get_terrain()
    xs = np.linspace(0, 300, 301)
    Z = np.array([T.heights(xs, np.full_like(xs, z)) for z in xs])
    water = np.array([[is_water(x, z) for x in xs] for z in xs])
    fig, ax = plt.subplots(figsize=(9, 8.5))
    im = ax.imshow(Z, origin="lower", extent=(0, 300, 0, 300), cmap="YlGn_r", alpha=0.9)
    ax.contour(xs, xs, Z, levels=range(4, 22, 2), colors="k", linewidths=0.3, alpha=0.4)
    ax.imshow(
        np.ma.masked_where(~water, water),
        origin="lower",
        extent=(0, 300, 0, 300),
        cmap="Blues",
        vmin=0,
        vmax=1.3,
        alpha=0.8,
    )
    ax.add_patch(
        Polygon(w.AREA_POLY, closed=True, fill=False, ec="red", lw=2, ls="--", label="적 영역")
    )
    colors = {"House002": "#b91c1c", "Rock002": "#57534e", "Tree004": "#14532d"}
    seen = set()
    for o in m["obstacles"]:
        k = pf.kind_of(o["prefabName"])
        b = pf.box(o)
        lab = (
            {"House002": "집 House002", "Rock002": "바위 Rock002", "Tree004": "나무 Tree004"}[k]
            if k not in seen
            else None
        )
        seen.add(k)
        if k == "Tree004":
            ax.plot(
                (b.x_min + b.x_max) / 2,
                (b.z_min + b.z_max) / 2,
                "o",
                ms=3,
                color=colors[k],
                label=lab,
            )
        else:
            ax.add_patch(
                Rectangle(
                    (b.x_min, b.z_min),
                    b.x_max - b.x_min,
                    b.z_max - b.z_min,
                    color=colors[k],
                    label=lab,
                )
            )
    for i, (name, lane) in enumerate(HIDE_LANES.items()):
        L = np.array(lane)
        ax.plot(
            L[:, 0],
            L[:, 1],
            "-",
            color="#f97316",
            lw=2.5,
            label="가림 길 (적 hide_pass)" if i == 0 else None,
        )
    R = np.array(route)
    ax.plot(R[:, 0], R[:, 1], "--", color="#1d4ed8", lw=1.5, label="최단경로 (위험 무시)")
    V = np.array(viewers)
    ax.plot(V[:, 0], V[:, 1], ".", color="#1d4ed8", ms=4)
    ax.plot(*w.START, "s", color="#1d4ed8", ms=10)
    ax.text(w.START[0] - 30, w.START[1] - 12, "Start", color="#1d4ed8", weight="bold")
    ax.plot(*w.FINISH, "*", color="#1d4ed8", ms=14)
    ax.text(w.FINISH[0] + 4, w.FINISH[1] - 10, "Finish", color="#1d4ed8", weight="bold")
    ax.plot(*w.ENEMY_START, "^", color="red", ms=10, label="적 시작")
    for gap, ls in ((150, ":"),):
        G = np.array([[w.area_gap((x, z)) for x in xs[::3]] for z in xs[::3]])
        ax.contour(xs[::3], xs[::3], G, levels=[gap], colors="red", linewidths=1, linestyles=ls)
    ax.plot([], [], ":", color="red", label="적 영역에서 150 m")
    ax.set_xlim(0, 300), ax.set_ylim(0, 300)
    ax.set_xlabel("x (m)"), ax.set_ylabel("z (m)")
    ax.set_title(
        f"M5 원거리 맵 ({w.MAP_NAME}.map): 집 {sum(o['prefabName'].startswith('House') for o in m['obstacles'])}, "
        f"바위 {sum(o['prefabName'].startswith('Rock') for o in m['obstacles'])}, 나무 {sum(o['prefabName'].startswith('Tree') for o in m['obstacles'])}"
    )
    ax.legend(loc="upper right", fontsize=8)
    fig.colorbar(im, ax=ax, shrink=0.7, label="땅 높이 (m)")
    FIG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG, dpi=110, bbox_inches="tight")
    print(f"[그림] {FIG}")


if __name__ == "__main__":
    m, rocks = build()
    route, viewers, _ = check(m)
    for o in m["obstacles"]:
        o.pop("_hide", None)
    OUT.write_text(json.dumps(m, indent=4), encoding="utf-8")
    print(f"[완료] {OUT.name}: 물체 {len(m['obstacles'])}개 / 바위 묶음 {len(rocks)}곳 {rocks}")
    draw(m, rocks, route, viewers)
