# ============================================================
# 셀16-1: experiments/planning/m2/run_checkpoint.py
#  - M2 가상 주행: 목적지로 가다가 위험 구역에 들어가면 가장 가까운 진지로 방향 전환
#  - 비교: 직선 기준 선택(틀릴 수 있음) vs 경로 기준 선택(우리 방법)
#  - 판정: 진지마다 A*로 구한 정답과 같은지
#  - 저장: logs/M2/날짜_2_진지찾기함정테스트_번호.png / .json
#  - 실행: python -m experiments.planning.m2.run_checkpoint  (다른 지도: python -m experiments.planning.m2.run_checkpoint data\maps\파일.json)
# ============================================================
import json
import math
import sys
import time

from tank_autonomy.decide.planning.common.astar import astar
from tank_autonomy.decide.planning.common.config import MAPS_DIR, TANK_SPEED
from tank_autonomy.decide.planning.common.grid_map import build_grid
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common.map_loader import load_map
from tank_autonomy.decide.planning.common.smoothing import path_length, smooth_path
from tank_autonomy.decide.planning.m2.checkpoint import (
    choose_by_straight,
    choose_nearest,
    judge,
    oracle,
)

STAGE = 2
TEST_LABEL = "진지찾기함정테스트"
DEFAULT = MAPS_DIR / "test_map_05_checkpoint.json"
DT = 0.1  # 가상 주행 시간 간격 (초)


def point_at(wps, d):
    """경로점 리스트를 따라 출발점에서 거리 d만큼 간 위치"""
    for i in range(len(wps) - 1):
        seg = math.dist(wps[i], wps[i + 1])
        if d <= seg:
            u = d / seg if seg > 0 else 0.0
            return (
                wps[i][0] + (wps[i + 1][0] - wps[i][0]) * u,
                wps[i][1] + (wps[i + 1][1] - wps[i][1]) * u,
            )
        d -= seg
    return wps[-1]


def drive_until_danger(wps, zones, speed=TANK_SPEED, dt=DT):
    """
    경로를 따라 dt초씩 가상 주행하다가 위험 구역에 들어가면 멈춤
    반환: (주행 궤적, 신호 시각, 신호 위치, 들어간 위험 구역)  / 끝까지 안 들어가면 신호 None
    """
    total = path_length(wps)
    trail, t = [], 0.0
    while True:
        d = min(speed * t, total)
        p = point_at(wps, d)
        trail.append(p)
        for z in zones:
            if z.contains(p):
                return trail, t, p, z
        if d >= total:
            return trail, t, None, None
        t += dt


def main(map_path=None):
    # 그림 도구는 실행할 때만 필요 (자동 테스트는 matplotlib 없이 돌게)
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    from tank_autonomy.decide.planning.common import viz

    m = load_map(map_path or DEFAULT)
    g = build_grid(m)

    # 1) 목적지 경로 계획
    r = astar(g, m.start, m.goal)
    if not r.found:
        print("목적지 경로 실패:", r.message)
        return
    goal_wps = smooth_path(g, r.cells, m.start, m.goal)

    # 2) 가상 주행 -> 위험 구역 진입
    trail, t_sig, p_sig, zone = drive_until_danger(goal_wps, m.danger_zones)
    print(f"[M2] 지도 {m.name} / 목적지 경로 {path_length(goal_wps):.1f}")
    if p_sig is None:
        print("  위험 구역에 들어가지 않고 목적지 도착 (진지 찾기 안 함)")
        return
    print(
        f"  ⚠ {t_sig:.1f}초: 위험 구역 {zone.id} 진입 at ({p_sig[0]:.1f}, {p_sig[1]:.1f}) -> 진지 찾기"
    )

    # 3) 진지 선택: 우리 방법 (판단 시간 측정)
    t0 = time.perf_counter()
    ch = choose_nearest(g, p_sig, m.checkpoints)
    decide_ms = (time.perf_counter() - t0) * 1000
    # 비교: 직선 기준 -> 그 진지까지 실제 경로
    st = choose_by_straight(p_sig, m.checkpoints)
    r_st = astar(g, p_sig, st.pos, goal_radius=st.radius)
    st_wps = smooth_path(g, r_st.cells, p_sig) if r_st.found else []
    # 정답
    rows = oracle(g, p_sig, m.checkpoints)
    ok, msg = judge(ch, rows)

    t_arrive = t_sig + decide_ms / 1000 + ch.eta_sec if ch.found else math.inf
    print(
        f"  ▶ 우리 방법(경로 기준): {ch.checkpoint.id} / 경로 {ch.length:.1f} / 판단 {decide_ms:.1f} ms / "
        f"진지 도착 예상 {t_arrive:.1f}초 (신호 후 {t_arrive - t_sig:.1f}초)"
    )
    print(
        f"  ▷ 직선 기준(비교):     {st.id} / 직선 {math.dist(p_sig, st.pos) - st.radius:.1f} / "
        f"실제 경로 {path_length(st_wps):.1f} (신호 후 {path_length(st_wps) / TANK_SPEED:.1f}초)"
    )
    print("  정답 순위 (진지마다 A*):")
    for i, (cp, cost, length) in enumerate(rows, 1):
        mark = " ← 우리 선택" if ch.found and cp.id == ch.checkpoint.id else ""
        mark += " ← 직선 선택" if cp.id == st.id else ""
        print(
            f"    {i}. {cp.id}: 실제 경로 {length:6.1f} / 직선 {math.dist(p_sig, cp.pos) - cp.radius:6.1f}{mark}"
        )
    print(f"  판정: {msg}")

    # 4) 저장
    base = log_base(STAGE, TEST_LABEL)
    result = {
        "map": m.name,
        "success": ok,
        "result": msg,
        "signal": {
            "time_sec": round(t_sig, 2),
            "pos": [round(p_sig[0], 1), round(p_sig[1], 1)],
            "zone": zone.id,
        },
        "ours": {
            "checkpoint": ch.checkpoint.id if ch.found else None,
            "length": round(ch.length, 2),
            "decide_ms": round(decide_ms, 1),
            "arrive_after_signal_sec": round(t_arrive - t_sig, 2),
        },
        "straight": {"checkpoint": st.id, "real_length": round(path_length(st_wps), 2)},
        "oracle": [{"checkpoint": cp.id, "length": round(L, 2)} for cp, _, L in rows],
    }
    out_json = with_ext(base, "json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    fig, ax = viz.new_figure(
        f"M2 진지 찾기: 신호 {t_sig:.1f}초 → 우리 {ch.checkpoint.id}({ch.length:.0f}) "
        f"vs 직선 {st.id}({path_length(st_wps):.0f})  [{'성공' if ok else '실패'}]"
    )
    viz.draw_map(ax, m, g)
    for z in m.danger_zones:  # 위험 구역: 빨간 동그라미
        ax.add_patch(
            Circle(z.pos, z.radius, facecolor="#ef4444", alpha=0.18, edgecolor="#dc2626", lw=1.5)
        )
        ax.text(
            z.x,
            z.z - z.radius - 6,
            z.id,
            ha="center",
            fontsize=8,
            color="#b91c1c",
            fontweight="bold",
        )
    viz.draw_path(
        ax, goal_wps, color="#93c5fd", label="원래 목적지 경로", lw=1.5, marker=None, style="--"
    )
    viz.draw_path(ax, trail, color="#1d4ed8", label="신호 전까지 주행", lw=2.5, marker=None)
    ax.plot(
        *p_sig, "X", color="#dc2626", markersize=12, label=f"위험 신호 ({t_sig:.1f}초)", zorder=6
    )
    ax.plot(
        [p_sig[0], st.pos[0]],
        [p_sig[1], st.pos[1]],
        ":",
        color="#dc2626",
        lw=1.5,
        label=f"직선 기준 {st.id} (자로 잰 선)",
    )
    viz.draw_path(
        ax, st_wps, color="#9ca3af", label=f"{st.id}까지 실제 경로", lw=2, marker=None, style="--"
    )
    viz.draw_path(ax, ch.waypoints, color="#f59e0b", label=f"우리 방법 {ch.checkpoint.id}", lw=3)
    ax.legend(loc="upper right", fontsize=7)
    out_png = viz.save(fig, with_ext(base, "png"))
    print(f"  저장: logs/M2/{out_png.name}, {out_json.name}")
    plt.show()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
