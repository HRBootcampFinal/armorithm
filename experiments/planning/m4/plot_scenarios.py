# ============================================================
# experiments/planning/m4/plot_scenarios.py  (지금 시나리오 파일의 배치를 조건대로인지 검사하고 그림으로)
#  - 실행: python -m experiments.planning.m4.plot_scenarios   -> logs/M4/m4_5_scenarios.png
#  - 배치(m4_scenarios.json)를 다시 만들었으면 이것도 다시 실행 (그림은 저절로 안 바뀜)
# ============================================================
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse, Rectangle

from tank_autonomy.decide.planning.common.water import is_water
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import scenario as sn
from tank_autonomy.decide.planning.m4 import sight as si

OUT = Path(__file__).resolve().parents[3] / "logs" / "M4" / "m4_5_scenarios.png"
LABEL = {
    "A1": (-110, 14),
    "A2": (30, 48),
    "A3": (-95, -72),
    "A5": (-10, -62),
    "B3": (12, -14),
    "B5": (-5, -22),
}  # 이름표끼리 겹치는 것만 옮김 (점)


def main():
    tl, S, scs = sn.Timeline(), si.Sight(), sn.load()
    g = np.arange(0.5, 300, 1.0)
    H = np.array([[S.T.height(x, z) for x in g] for z in g])
    W = np.array([[bool(is_water(x, z)) for x in g] for z in g])
    plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False})
    fig, axes = plt.subplots(1, 2, figsize=(17, 9), dpi=100)
    for ax, kind, col, title in zip(
        axes, "AB", ("#dc2626", "#7c3aed"), ("A: 장애물 뒤에서 나옴", "B: 언덕 밑에서 올라옴")
    ):
        ax.imshow(H, origin="lower", extent=(0, 300, 0, 300), cmap="summer", alpha=0.75)
        ax.imshow(
            np.ma.masked_where(~W, W),
            origin="lower",
            extent=(0, 300, 0, 300),
            cmap="Blues",
            vmin=0,
            vmax=1.4,
        )
        for o in ob.load_boxes()[0]:
            ax.add_patch(
                Rectangle((o.x_min, o.z_min), o.x_max - o.x_min, o.z_max - o.z_min, color="#111827")
            )
        P = d.load_places()
        for c in P["checkpoints"]:
            ax.add_patch(
                Ellipse((c["x"], c["z"]), c["w"], c["h"], fill=False, ec="red", lw=1.5, ls=":")
            )
            ax.text(
                c["x"],
                c["z"],
                str(c["id"]),
                color="red",
                ha="center",
                va="center",
                fontsize=12,
                weight="bold",
            )
        ax.plot(*tl.xy.T, color="#ea580c", lw=2.2)
        for k in ("start", "finish"):
            ax.text(
                P[k]["x"], P[k]["z"], k.capitalize(), color="#1d4ed8", weight="bold", ha="center"
            )
        for name, sc in scs.items():
            if sc["kind"] != kind:
                continue
            ok, r = sn.check(sc, tl, S)
            print(name, "조건 맞음" if ok else f"조건 어긋남: {r}", sc["expect"], flush=True)
            r = r if ok else sn.play(sc, tl, S, sn.LAGS[1])
            if r is None:
                continue
            (ux, uz), (ex, ez), a = r["us"], r["enemy"], math.radians(sc["gun"][0])
            ax.plot([ux, ex], [uz, ez], ls="--", lw=1, color=col)
            ax.plot(*zip(sc["spot"], (ex, ez)), lw=2.5, color=col)
            ax.annotate(
                "",
                (ex + 22 * math.sin(a), ez + 22 * math.cos(a)),
                (ex, ez),
                arrowprops={"arrowstyle": "-|>", "color": "black", "lw": 1.8},
            )
            ax.plot(*sc["spot"], "o", mfc="white", mec=col, ms=9)
            ax.plot(ex, ez, "o", color=col, ms=9)
            ax.plot(ux, uz, "s", color="#ea580c", mec="white", ms=8)
            ax.annotate(
                f"{name} → 진지 {sc['expect']['cp']}",
                sc["spot"],
                LABEL.get(name, (8, 8)),
                textcoords="offset points",
                color="white",
                weight="bold",
                bbox={"boxstyle": "round,pad=0.2", "fc": col, "ec": "none"},
            )
        ax.set(xlim=(0, 300), ylim=(0, 300), aspect="equal", title=title)
    fig.suptitle(
        "M4-5 불리한 상황 배치  (흰 동그라미 = 적이 숨은 자리, 색 동그라미 = 발견되는 자리, 검은 화살표 = 적 포신 방향, 주황 네모 = 그때 우리 위치)"
    )
    fig.tight_layout()
    fig.savefig(OUT)
    print("저장:", OUT)


if __name__ == "__main__":
    main()
