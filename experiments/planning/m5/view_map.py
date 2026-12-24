# ============================================================
# 셀47-8: experiments/planning/m5/view_map.py  (M5: 맵 어디에서 적 영역이 보이나)
#  - 칸마다: 적 영역 칸(10 m 간격) 중 '적 포탑이 폭 전체로 보이는' 비율 (tank_autonomy/decide/planning/m5/sight.exposed, 지형 + 물체 높이)
#    지형만 / 물체까지 두 가지. 우리 최단경로를 겹쳐 그림
#  - 실행: python -m experiments.planning.m5.view_map [칸 간격 m = 10]   결과: logs/M5/m5_2_view_map.png, data/m5_view_map.npz
# ============================================================
import sys

import numpy as np

from tank_autonomy.decide.planning.common.terrain import ROOT
from tank_autonomy.decide.planning.m5 import baseline as bl
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.sight import Sight, load_objects

STEP = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
OUT = ROOT / "logs" / "M5" / "m5_2_view_map.png"


def compute():
    full, bare = Sight(load_objects(w.MAP_NAME)), Sight([])
    cells = [(x, z) for x in range(5, 130, 10) for z in range(5, 140, 10) if w.in_area(x, z)]
    g = np.arange(STEP / 2, 300, STEP)
    V = np.full((2, len(g), len(g)), np.nan)
    for i, z in enumerate(g):
        for j, x in enumerate(g):
            if w.in_area(x, z, 5):
                continue
            for k, S in enumerate((bare, full)):
                V[k, i, j] = np.mean([S.exposed((x, z), c) for c in cells])
    return g, V


def draw(g, V):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    plt.rcParams["font.family"] = "Malgun Gothic"
    r = bl.make_route().pts
    fig, axs = plt.subplots(1, 2, figsize=(14, 6.5))
    for ax, k, name in ((axs[0], 0, "지형만"), (axs[1], 1, "지형 + 집·바위·나무")):
        im = ax.imshow(
            V[k] * 100, origin="lower", extent=(0, 300, 0, 300), cmap="viridis", vmin=0, vmax=60
        )
        ax.add_patch(Polygon(w.AREA_POLY, closed=True, fill=False, ec="red", lw=2, ls="--"))
        ax.plot(r[:, 0], r[:, 1], "w--", lw=1.5, label="순수 최단경로")
        ax.plot(*w.START, "ws", ms=8), ax.plot(*w.FINISH, "w*", ms=12)
        ax.set_title(f"적 영역 중 보이는 비율 (%) - {name}")
        ax.legend(loc="upper right", fontsize=8)
        fig.colorbar(im, ax=ax, shrink=0.8)
    fig.savefig(OUT, dpi=100, bbox_inches="tight")
    print(f"[그림] {OUT}")


if __name__ == "__main__":
    g, V = compute()
    np.savez(ROOT / "data" / "m5_view_map.npz", g=g, V=V)
    r = bl.make_route().pts
    on = [
        V[1, int(z // STEP), int(x // STEP)]
        for x, z in r[::5]
        if not np.isnan(V[1, int(z // STEP), int(x // STEP)])
    ]
    print(
        f"[보이는 비율] 맵 전체(영역 밖) 지형만: 중간 {np.nanmedian(V[0]) * 100:.0f}% / 물체까지: 중간 {np.nanmedian(V[1]) * 100:.0f}%, 30% 넘는 칸 {np.nanmean(V[1] > 0.3) * 100:.0f}%"
    )
    print(
        f"[보이는 비율] 순수 최단경로 위: 중간 {np.median(on) * 100:.0f}% / 최대 {max(on) * 100:.0f}%"
    )
    draw(g, V)
