# ============================================================
# 셀10-1: experiments/planning/m1/run_stage1.py  (파일 이름 규칙 적용판)
#  - M1 공식 실행: 지형만 보고 목적지 경로 + 가장 가까운 진지 경로
#  - 저장: 날짜_1_테스트지도경로_번호.json / .png
#  - 실행: python -m experiments.planning.m1.run_stage1  (다른 지도: python -m experiments.planning.m1.run_stage1 data\maps\파일.json)
# ============================================================
import sys
import json
import math

import matplotlib.pyplot as plt

from tank_autonomy.decide.planning.common.config import INFLATE, CELL
from tank_autonomy.decide.planning.common.map_loader import load_map
from tank_autonomy.decide.planning.common.grid_map import build_grid, check_points
from tank_autonomy.decide.planning.common.astar import astar, nearest_goal
from tank_autonomy.decide.planning.common.smoothing import (
    smooth_path,
    path_length,
    turn_stats,
    line_free,
)
from tank_autonomy.decide.planning.common.log_utils import log_base, with_ext
from tank_autonomy.decide.planning.common import viz

STAGE = 1
TEST_LABEL = "테스트지도경로"


def main(map_path=None):
    m = load_map(map_path)
    g = build_grid(m)
    print(f"[M1] 지도 {m.name} / 격자 {g.n}x{g.n} (칸 {CELL}) / 안전 여유 {INFLATE}")

    bad = check_points(g, m)
    if bad:
        print("  ⚠ 막힌 칸에 있는 점:", ", ".join(bad))

    result = {"map": m.name, "cell": CELL, "inflate": INFLATE}

    # 1) 목적지 경로
    r = astar(g, m.start, m.goal)
    if r.found:
        wps = smooth_path(g, r.cells, m.start, m.goal)
        turns, total_turn = turn_stats(wps)
        safe = all(line_free(g, wps[i], wps[i + 1]) for i in range(len(wps) - 1))
        print(
            f"  [목적지] 길이 {path_length(wps):.1f} (직선 {math.dist(m.start, m.goal):.1f}) / "
            f"경로점 {len(wps)}개 / 꺾임 {turns}번 {total_turn:.0f}° / {r.elapsed_ms:.1f} ms / 충돌검사 {'OK' if safe else 'FAIL'}"
        )
        result["goal_path"] = {
            "found": True,
            "length": round(path_length(wps), 2),
            "turns": turns,
            "total_turn_deg": round(total_turn, 1),
            "elapsed_ms": round(r.elapsed_ms, 1),
            "waypoints": [[round(p[0], 2), round(p[1], 2)] for p in wps],
        }
    else:
        wps = []
        print("  [목적지] 실패:", r.message)
        result["goal_path"] = {"found": False, "message": r.message}

    # 2) 가장 가까운 진지
    cps = m.checkpoints
    cp_wps, cp_name = [], "-"
    if cps:
        r2 = nearest_goal(g, m.start, [c.pos for c in cps], [c.radius for c in cps])
        if r2.found:
            cp_name = cps[r2.goal_index].id
            cp_wps = smooth_path(g, r2.cells, m.start)
            print(
                f"  [진지] 가장 가까운 진지 {cp_name} / 길이 {path_length(cp_wps):.1f} / {r2.elapsed_ms:.1f} ms"
            )
            result["checkpoint_path"] = {
                "found": True,
                "checkpoint": cp_name,
                "length": round(path_length(cp_wps), 2),
                "elapsed_ms": round(r2.elapsed_ms, 1),
                "waypoints": [[round(p[0], 2), round(p[1], 2)] for p in cp_wps],
            }
        else:
            print("  [진지] 실패:", r2.message)
            result["checkpoint_path"] = {"found": False, "message": r2.message}

    # 3) 저장 (json과 png가 같은 이름)
    base = log_base(STAGE, TEST_LABEL)
    out_json = with_ext(base, "json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    fig, ax = viz.new_figure(f"M1 {m.name}: 목적지 {path_length(wps):.1f} / 진지 {cp_name}")
    viz.draw_map(ax, m, g)
    viz.draw_path(ax, wps, label="목적지 경로", numbered=True)
    viz.draw_path(ax, cp_wps, color="#f59e0b", label=f"진지 경로({cp_name})", lw=2, style="--")
    ax.legend(loc="upper left", fontsize=8)
    out_png = viz.save(fig, with_ext(base, "png"))
    print(f"  저장: {out_json.name}, {out_png.name}")
    plt.show()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
