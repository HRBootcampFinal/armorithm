# ============================================================
# 셀31: experiments/planning/m3/run_m3.py  (M3 가상 주행 + 그림 저장)
#  - 왜 필요한가
#      1) 시뮬레이터에 가기 전에 '컴퓨터 안에서' M3 전체 흐름을 한 번에 확인
#           목적지로 주행 -> 적 발견(150 안 + 직선 안 막힘) -> 안전 진지 선택 -> 진지에서 목적지로
#      2) M2(시간만)와 M3(안전 진지)를 같은 지점에서 비교 -> M3를 왜 하는지 그림 한 장으로 보여 줌
#      3) 적 시야(빨간 칸 = 보임, 나머지 = 그림자/사거리 밖)를 지도 위에 칠해서 팀원·멘토 설명용 자료
#      4) 결과를 logs/M3에 PNG + JSON으로 저장 -> 나중에 시뮬레이터 결과와 1:1 비교
#  - 적 위치는 지도 json의 "enemy" 항목 (지금은 정답지 = ground truth)
#  - 실행: python -m experiments.planning.m3.run_m3                (기본: test_map_07_enemy.json)
#          python -m experiments.planning.m3.run_m3 다른지도.json
# ============================================================
import itertools
import json
import math
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle

from tank_autonomy.decide.planning.common import viz
from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.config import LOGS_DIR, MAPS_DIR, TANK_SPEED
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common.map_loader import load_map
from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path
from tank_autonomy.decide.planning.m2.checkpoint import ACCEL, bearing, choose_fastest
from tank_autonomy.decide.planning.m2.wall_checkpoints import checkpoints_from_walls, split_walls
from tank_autonomy.decide.planning.m3.los import ENEMY_RANGE, can_see
from tank_autonomy.decide.planning.m3.risk_map import build_exposure
from tank_autonomy.decide.planning.m3.safe_checkpoint import (
    choose_safe,
    is_hidden,
    judge_safe,
    oracle_safe,
    polyline_exposure,
    smooth_safe,
)

DEFAULT = MAPS_DIR / "test_map_07_enemy.json"
BRAKE_SEC = 1.1  # 달리던 중 제동해서 계획 시작 (M2 자체 점검과 같은 값)


def load_enemy(path):
    """지도 json의 "enemy" 항목 -> ((x, z), 사거리)"""
    with open(path, encoding="utf-8") as f:
        e = json.load(f).get("enemy")
    if not e:
        raise ValueError(f'{path}에 "enemy" 항목이 없어요')
    return (float(e["x"]), float(e["z"])), float(e.get("range", ENEMY_RANGE))


def drive_until_enemy(wps, enemy, obstacles, rng, step=1.0):
    """
    목적지 경로를 1씩 따라가며 '적이 150 안 + 직선이 안 막힘'이 처음 되는 지점 찾기 (= 적 발견)
    반환: (지나온 점들, 발견 지점, 그때 차체 방향, 그때 속도) / 발견 못 하면 발견 지점 None
    속도는 정지에서 가속한 값 (최고속도 제한)
    """
    trail, s = [wps[0]], 0.0
    for a, b in itertools.pairwise(wps):
        n = max(1, int(math.dist(a, b) / step))
        hd = bearing(a, b)
        for k in range(1, n + 1):
            p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            s += math.dist(trail[-1], p)
            trail.append(p)
            if math.dist(p, enemy) <= rng and can_see(enemy, p, obstacles, rng):
                v = min(TANK_SPEED, math.sqrt(2 * ACCEL * s))
                return trail, p, hd, v
    return trail, None, None, 0.0


def main(path):
    m = load_map(path)
    enemy, rng = load_enemy(path)
    walls, _ = split_walls(m.obstacles)
    m.checkpoints = checkpoints_from_walls(walls, m.map_size)
    g = build_grid(m)
    em = build_exposure(g, enemy, m.obstacles, rng)
    print(f"[M3] 지도 {m.name} / 적 {enemy} 사거리 {rng:.0f} / 진지 후보 {len(m.checkpoints)}개")
    print(f"  {em.summary()}")

    # 1) 목적지로 주행하다 적 발견
    r = astar(g, m.start, m.goal)
    goal_wps = smooth_path(g, r.cells, m.start, m.goal)
    trail, p_det, hd, v = drive_until_enemy(goal_wps, enemy, m.obstacles, rng)
    if p_det is None:
        print("  적을 발견하지 못함 (경로가 사거리 밖이거나 계속 가려짐)")
        return
    d_det = math.dist(p_det, enemy)
    print(
        f"1) 적 발견: ({p_det[0]:.1f}, {p_det[1]:.1f}) / 적까지 {d_det:.1f} / 차체 {hd:.0f}° / 속도 {v:.1f}"
    )

    # 2) 진지별 숨음 여부
    print("2) 진지 후보 (3점 모두 안 보여야 숨음)")
    for cp in m.checkpoints:
        print(
            f"     {cp.id}: ({cp.x:5.1f}, {cp.z:5.1f})  {'숨음' if is_hidden(cp, enemy, m.obstacles, rng) else '보임'}"
        )

    # 3) M2 vs M3 (같은 지점, 같은 출발 조건)
    kw = {"v0": v, "brake_sec": BRAKE_SEC if v > 1 else 0.0}
    m2 = choose_fastest(g, p_det, m.checkpoints, hd, **kw)
    m2_hidden = is_hidden(m2.checkpoint, enemy, m.obstacles, rng)
    m2_exp = polyline_exposure(g, em.vis, m2.waypoints) / TANK_SPEED
    print(
        f"3) M2 (시간만)   : {m2.checkpoint.id} / 도착 {m2.eta_sec:.1f}초 / 가는 길 노출 {m2_exp:.1f}초 / "
        f"진지 {'숨음' if m2_hidden else '보임 <- 도착해도 적에게 노출'}"
    )

    ch = choose_safe(g, p_det, m.checkpoints, hd, enemy, m.obstacles, exposure=em, rng=rng, **kw)
    _ok, msg = judge_safe(
        ch, oracle_safe(g, p_det, m.checkpoints, hd, enemy, m.obstacles, exposure=em, rng=rng, **kw)
    )
    print(
        f"4) M3 (안전 진지): {ch.checkpoint.id} / 도착 {ch.eta_sec:.1f}초 + 노출 {ch.exposure_sec:.1f}초 "
        f"= 점수 {ch.score:.1f} / 숨는 진지 {ch.n_hidden}/{ch.n_total}개 / 판단 {ch.elapsed_ms:.0f} ms"
    )
    print(f"   판정: {msg}")

    # 4) 진지 -> 목적지 (노출 비용 넣은 최단경로) vs 그냥 최단경로
    rg0 = astar(g, ch.checkpoint.pos, m.goal)
    rg1 = astar(g, ch.checkpoint.pos, m.goal, cost_map=em.cost_map)
    w0 = smooth_path(g, rg0.cells, ch.checkpoint.pos, m.goal)
    w1 = smooth_safe(g, rg1.cells, ch.checkpoint.pos, em.vis)
    if math.dist(w1[-1], m.goal) > 0.5:
        w1 = w1 + [m.goal]
    e0 = polyline_exposure(g, em.vis, w0) / TANK_SPEED
    e1 = polyline_exposure(g, em.vis, w1) / TANK_SPEED
    print(
        f"5) 진지 -> 목적지: 그냥 최단 {path_length(w0):.1f} (노출 {e0:.1f}초) / "
        f"노출 피함 {path_length(w1):.1f} (노출 {e1:.1f}초)"
    )

    # ---------- 그림 ----------
    fig, ax = viz.new_figure(f"M3 안전 진지: M2 {m2.checkpoint.id} vs M3 {ch.checkpoint.id}")
    viz.draw_map(ax, m, g)
    shade = np.ma.masked_where(~em.vis, em.vis.astype(float))
    ax.imshow(
        shade.T,
        origin="lower",
        extent=(0, m.map_size, 0, m.map_size),
        cmap=ListedColormap(["#ef4444"]),
        alpha=0.18,
        zorder=0,
    )
    ax.add_patch(Circle(enemy, rng, fill=False, edgecolor="#dc2626", lw=1, ls=":"))
    ax.plot(*enemy, "s", color="#dc2626", markersize=11, label="적 (정지)", zorder=7)
    for cp in m.checkpoints:
        hidden = is_hidden(cp, enemy, m.obstacles, rng)
        ax.text(
            cp.x + 3,
            cp.z + 3,
            cp.id,
            fontsize=7,
            color="#15803d" if hidden else "#b91c1c",
            zorder=8,
        )
    viz.draw_path(
        ax, goal_wps, color="#93c5fd", label="원래 목적지 경로", lw=1.5, marker=None, style="--"
    )
    viz.draw_path(ax, trail, color="#1d4ed8", label="적 발견 전까지 주행", lw=2.5, marker=None)
    ax.plot(*p_det, "X", color="#dc2626", markersize=12, label="적 발견", zorder=6)
    viz.draw_path(
        ax,
        m2.waypoints,
        color="#9ca3af",
        label=f"M2 {m2.checkpoint.id} (보임)" if not m2_hidden else f"M2 {m2.checkpoint.id}",
        lw=2,
        style="--",
    )
    viz.draw_path(ax, ch.waypoints, color="#f59e0b", label=f"M3 {ch.checkpoint.id} (숨음)", lw=3)
    viz.draw_path(ax, w1, color="#16a34a", label="진지 -> 목적지 (노출 피함)", lw=2, marker=None)
    ax.legend(loc="lower left", fontsize=7)

    base = log_base(3, "M3가상주행")
    out = viz.save(fig, with_ext(base, "png"))
    summary = {
        "map": m.name,
        "source": "ground_truth",
        "enemy": enemy,
        "range": rng,
        "detect": {"pos": p_det, "dist": d_det, "heading": hd, "speed": v},
        "m2": {
            "id": m2.checkpoint.id,
            "eta": m2.eta_sec,
            "exposure_sec": m2_exp,
            "hidden": m2_hidden,
        },
        "m3": {
            "id": ch.checkpoint.id,
            "eta": ch.eta_sec,
            "exposure_sec": ch.exposure_sec,
            "score": ch.score,
            "safe": ch.safe,
            "n_hidden": ch.n_hidden,
            "n_total": ch.n_total,
            "ms": ch.elapsed_ms,
            "judge": msg,
            "waypoints": ch.waypoints,
        },
        "to_goal": {
            "plain_len": path_length(w0),
            "plain_exp": e0,
            "safe_len": path_length(w1),
            "safe_exp": e1,
            "waypoints": w1,
        },
    }
    with open(with_ext(base, "json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(f"[저장] logs/M3/{out.name} (+ .json)")
    plt.show()


if __name__ == "__main__":
    LOGS_DIR.joinpath("M3").mkdir(parents=True, exist_ok=True)
    main(sys.argv[1] if len(sys.argv) > 1 else DEFAULT)
